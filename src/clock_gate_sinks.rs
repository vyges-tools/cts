// SPDX-License-Identifier: Apache-2.0
//! Clock gates as sinks of their parent tree (OpenROAD #12261, with the shared partition of
//! #12100, both in the 8ba99774 pin).
//!
//! A placed clock gate that drives only registers, and fits one sink cluster with them, is not the
//! root of a subtree of its own: it becomes a sink of the tree above it and drives its registers
//! directly. A gate whose registers do not fit is first split: its register clock pins are halved
//! along the longer side of their box until each part fits, the gate keeps the part nearest it,
//! and a copy of the gate drives each other part. The gates that end as sinks are then sized to
//! drive their cluster as the sink buffer drives a full one.
//!
//! One function per reference function, in the reference's order:
//! - [`register_clock_pins`] — `registerClockPins`: the register clock pins a gate drives, or none;
//! - [`bounding_box`] / [`fits_sink_cluster`] — `boundingBox` / `fitsSinkCluster`;
//! - [`partition_clock_pins`] — `partitionClockPins`: the halving (libc++ `nth_element`);
//! - [`is_clock_gate_sink`] — `isClockGateSink`;
//! - [`is_frozen_clock_net`] / [`is_clock_source`] — `isFrozenClockNet` / `isClockSource`;
//! - [`split_clock_gates_to_clusters`] — `splitClockGatesToClusters`: depth first from a root net;
//! - [`split_clock_gate_to_clusters`] — `splitClockGateToClusters`: one gate;
//! - [`clock_gate_cells`] — `clockGateCells`: the cells a gate may become;
//! - [`resize_clock_gate_sinks`] — `resizeClockGateSinks` (CTS-0232).

use crate::discovery::{get_single_output, is_leaf_pin_clock, is_sink, ClockDesign, Found, ITerm, Pin, SdcClock, Setup};
use crate::log::{refuse, Log, Res};
use std::collections::{BTreeSet, HashSet};
use vyges_sta::liberty::{Cell, Direction};

/// `ClockPins`: each register clock pin with its position (`computeITermPosition`).
pub type ClockPins = Vec<((i32, i32), ITerm)>;

/// `odb::Rect` after `mergeInit` and merges: `(xlo, ylo, xhi, yhi)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rect {
    pub xlo: i32,
    pub ylo: i32,
    pub xhi: i32,
    pub yhi: i32,
}

impl Rect {
    /// `mergeInit`: inverted, so the first merge sets it.
    pub fn merge_init() -> Rect {
        Rect { xlo: i32::MAX, ylo: i32::MAX, xhi: i32::MIN, yhi: i32::MIN }
    }
    pub fn merge(&mut self, p: (i32, i32)) {
        self.xlo = self.xlo.min(p.0);
        self.ylo = self.ylo.min(p.1);
        self.xhi = self.xhi.max(p.0);
        self.yhi = self.yhi.max(p.1);
    }
    pub fn dx(&self) -> i64 {
        i64::from(self.xhi) - i64::from(self.xlo)
    }
    pub fn dy(&self) -> i64 {
        i64::from(self.yhi) - i64::from(self.ylo)
    }
    /// `Rect::center`: integer halves of the corner sums.
    pub fn center(&self) -> (i32, i32) {
        (((i64::from(self.xlo) + i64::from(self.xhi)) / 2) as i32, ((i64::from(self.ylo) + i64::from(self.yhi)) / 2) as i32)
    }
}

/// `ClockPinPart`: a slice of the clock pins and its box.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockPinPart {
    pub begin: usize,
    pub end: usize,
    pub bbox: Rect,
}

/// What the gate stages read of the options (the values `CtsOptions` holds when
/// `populateTritonCTS` runs) and of the sink buffer.
#[derive(Debug, Clone, Default)]
pub struct GateSetup {
    /// `getSinkClustering()`.
    pub sink_clustering: bool,
    /// `getSinkClusteringSize()`, `getMaxDiameter()` (microns), `getDbUnitsPerMicron()`.
    pub sink_clustering_size: u32,
    pub max_diameter: f64,
    pub dbu: i32,
    /// `getSinkBuffer()`.
    pub sink_buffer: String,
    /// `wireClkCapacitance(cmdScene())`, per meter.
    pub wire_clk_cap: f64,
}

/// The split's counters (`splitGateCount_`, `splitGateCloneCount_`).
#[derive(Debug, Default)]
pub struct SplitCounts {
    pub gates: usize,
    pub clones: usize,
}

/// `registerClockPins(gateClockPin)`: the register clock pins a placed clock gate drives; empty
/// when it drives anything else, or CTS cannot size the gate or must leave it or its output net
/// alone.
pub fn register_clock_pins(d: &dyn ClockDesign, s: &Setup, clocks: &[SdcClock], f: &Found, gate_clock_pin: &ITerm) -> Res<ClockPins> {
    let gate = &gate_clock_pin.0;
    let master = d.inst_master(gate);
    let Some(cell) = d.liberty_cell(&master) else { return Ok(Vec::new()) };
    if !d.inst_is_placed(gate) || d.inst_is_fixed(gate) || d.inst_is_do_not_touch(gate) || !cell.is_clock_gate || clock_gate_cells(d, gate)?.is_empty() {
        return Ok(Vec::new());
    }
    let is_gate_clock = cell.port(&gate_clock_pin.1).is_some_and(|p| p.is_clock_gate_clock);
    let out = d.inst_first_output(gate);
    let net = out.as_ref().and_then(|o| d.iterm_net(o));
    let (Some(out), Some(net)) = (out, net) else { return Ok(Vec::new()) };
    if !is_gate_clock || !d.net_bterms(&net).is_empty() || f.clock_root_nets.contains(&net) || is_frozen_clock_net(d, s, &net) || is_clock_source(clocks, &out) {
        return Ok(Vec::new());
    }
    let mut pins = Vec::new();
    for load in d.net_iterms(&net) {
        if load == out {
            continue;
        }
        if !d.iterm_is_input_signal(&load, true) || d.inst_is_block(&load.0) || !is_sink(d, &load) {
            return Ok(Vec::new());
        }
        pins.push((d.iterm_position(&load), load));
    }
    Ok(pins)
}

/// `boundingBox(clockPins, begin, end)`.
pub fn bounding_box(pins: &ClockPins, begin: usize, end: usize) -> Rect {
    let mut b = Rect::merge_init();
    for (p, _) in &pins[begin..end] {
        b.merge(*p);
    }
    b
}

/// `fitsSinkCluster(options, count, bbox)`: at most the cluster size, and a half perimeter within
/// the max diameter (DBU, compared as a double).
pub fn fits_sink_cluster(g: &GateSetup, count: usize, b: &Rect) -> bool {
    count <= g.sink_clustering_size as usize && ((b.dx() + b.dy()) as f64) <= g.max_diameter * f64::from(g.dbu)
}

/// `partitionClockPins(clockPins, options)`: the pins halved along the longer box side until each
/// part fits a sink cluster, with a todo STACK (the last pushed, the upper half, taken first) and
/// libc++ `nth_element` at the middle. Empty when a single pin does not fit (only a cluster size
/// of 0 does that). Reorders `pins`.
pub fn partition_clock_pins(pins: &mut ClockPins, g: &GateSetup) -> Vec<ClockPinPart> {
    let mut parts = Vec::new();
    let mut todo = vec![(0usize, pins.len())];
    while let Some((lo, hi)) = todo.pop() {
        let bbox = bounding_box(pins, lo, hi);
        if fits_sink_cluster(g, hi - lo, &bbox) {
            parts.push(ClockPinPart { begin: lo, end: hi, bbox });
            continue;
        }
        if hi - lo == 1 {
            return Vec::new();
        }
        let by_x = bbox.dx() >= bbox.dy();
        let mid = lo + (hi - lo) / 2;
        crate::libcxx::nth_element(&mut pins[lo..hi], mid - lo, |a, b| if by_x { a.0 .0 < b.0 .0 } else { a.0 .1 < b.0 .1 });
        todo.push((lo, mid));
        todo.push((mid, hi));
    }
    parts
}

/// `isClockGateSink(gateClockPin)`: the gate's register clock pins, with the gate's location,
/// fit one sink cluster.
pub fn is_clock_gate_sink(d: &dyn ClockDesign, s: &Setup, clocks: &[SdcClock], f: &Found, gate_clock_pin: &ITerm) -> Res<bool> {
    let pins = register_clock_pins(d, s, clocks, f, gate_clock_pin)?;
    if pins.is_empty() {
        return Ok(false);
    }
    let mut b = bounding_box(&pins, 0, pins.len());
    b.merge(d.inst_location(&gate_clock_pin.0));
    Ok(fits_sink_cluster(&s.gate, pins.len(), &b))
}

/// `isFrozenClockNet(net)`: do-not-touch, special, or a `-skip_nets` net.
pub fn is_frozen_clock_net(d: &dyn ClockDesign, s: &Setup, net: &str) -> bool {
    d.net_is_do_not_touch(net) || d.net_is_special(net) || s.skip_nets.iter().any(|n| n == net)
}

/// `isClockSource(pin)`: some mode's SDC defines a clock on the pin (as `initOneClockTree` stops).
pub fn is_clock_source(clocks: &[SdcClock], pin: &ITerm) -> bool {
    is_leaf_pin_clock(clocks, &Pin::Term(pin.clone()))
}

/// `splitClockGatesToClusters(clkNet, occupiedPositions, visitedNets)`: each non-sink load's gate
/// split first; then, the loads collected AGAIN (the clones were connected to the net), each one
/// that is a clock gate sink recorded, the others followed through their single clock output
/// unless it is a clock source.
#[allow(clippy::too_many_arguments)]
pub fn split_clock_gates_to_clusters(d: &mut dyn ClockDesign, s: &Setup, clocks: &[SdcClock], f: &mut Found, net: &str, occupied: &mut BTreeSet<(i32, i32)>, visited: &mut HashSet<String>, counts: &mut SplitCounts) -> Res<()> {
    if !visited.insert(net.to_string()) || is_frozen_clock_net(d, s, net) {
        return Ok(());
    }
    let non_sink_loads = |d: &dyn ClockDesign| -> Vec<ITerm> { d.net_iterms(net).into_iter().filter(|t| d.iterm_is_input_signal(t, true) && !is_sink(d, t)).collect() };
    for t in non_sink_loads(d) {
        split_clock_gate_to_clusters(d, s, clocks, f, &t, occupied, counts)?;
    }
    for t in non_sink_loads(d) {
        if is_clock_gate_sink(d, s, clocks, f, &t)? {
            f.clock_gate_sinks.insert(t.0.clone());
            continue;
        }
        let Some(out) = get_single_output(d, f, &t) else { continue };
        let Some(out_net) = d.iterm_net(&out) else { continue };
        if !is_clock_source(clocks, &out) {
            split_clock_gates_to_clusters(d, s, clocks, f, &out_net, occupied, visited, counts)?;
        }
    }
    Ok(())
}

/// `splitClockGateToClusters(gateClockPin, occupiedPositions)`: the gate keeps the part nearest it
/// (the first of equal distances), moving to that part's centre when out of reach; a clone at the
/// centre of each other part drives that part.
pub fn split_clock_gate_to_clusters(d: &mut dyn ClockDesign, s: &Setup, clocks: &[SdcClock], f: &mut Found, gate_clock_pin: &ITerm, occupied: &mut BTreeSet<(i32, i32)>, counts: &mut SplitCounts) -> Res<()> {
    let gate = gate_clock_pin.0.clone();
    let mut pins = register_clock_pins(d, s, clocks, f, gate_clock_pin)?;
    if pins.is_empty() {
        return Ok(());
    }
    for t in d.inst_iterms(&gate) {
        if d.iterm_is_input_signal(&t, true) && d.iterm_net(&t).is_some_and(|n| d.net_is_do_not_touch(&n)) {
            return Ok(());
        }
    }
    if pins.iter().any(|(_, p)| d.inst_is_do_not_touch(&p.0)) {
        return Ok(());
    }
    let parts = partition_clock_pins(&mut pins, &s.gate);
    if parts.is_empty() {
        return Ok(());
    }
    let gate_pos = d.inst_location(&gate);
    // `std::ranges::min_element`: the FIRST least distance.
    let mut kept = 0;
    for (k, p) in parts.iter().enumerate() {
        if manhattan(p.bbox.center(), gate_pos) < manhattan(parts[kept].bbox.center(), gate_pos) {
            kept = k;
        }
    }
    let mut reach = parts[kept].bbox;
    reach.merge(gate_pos);
    if !fits_sink_cluster(&s.gate, parts[kept].end - parts[kept].begin, &reach) {
        resolve_location_collision(d, &gate, parts[kept].bbox.center(), occupied)?;
    }
    if parts.len() < 2 {
        return Ok(());
    }
    // The gate's name inside its module (`network_->name`): the clones and their nets are made in
    // that module (the gate output's scope), named from it.
    let local = d.inst_local_name(&gate);
    for (k, part) in parts.iter().enumerate() {
        if k == kept {
            continue;
        }
        // `makeNet("splitnet_" + localName, scope, ALWAYS_WITH_UNDERSCORE)`, then
        // `dbInst::create(.., "splitgate_" + localName, ALWAYS_WITH_UNDERSCORE, module)`: the net
        // is named first (the two counters are odb's own).
        let net = d.make_net_beside(&gate, &format!("splitnet_{local}"), "ALWAYS_WITH_UNDERSCORE")?;
        let clone = d.new_inst_name_beside(&gate, &format!("splitgate_{local}"), "ALWAYS_WITH_UNDERSCORE")?;
        d.make_split_gate(&gate, &clone, &net)?;
        for (_, sink) in &pins[part.begin..part.end] {
            d.move_sink_to_clone(sink, &clone)?;
        }
        // `staClockNets_` holds the net itself: a cross-module connection may have renamed it.
        let out = d.inst_first_output(&clone).ok_or_else(|| crate::log::Stop::Refused(format!("{clone}: no output")))?;
        f.sta_clock_nets.insert(d.iterm_net(&out).unwrap_or(net));
        resolve_location_collision(d, &clone, part.bbox.center(), occupied)?;
    }
    counts.gates += 1;
    counts.clones += parts.len() - 1;
    Ok(())
}

/// `odb::Point::manhattanDistance`.
fn manhattan(a: (i32, i32), b: (i32, i32)) -> i64 {
    (i64::from(a.0) - i64::from(b.0)).abs() + (i64::from(a.1) - i64::from(b.1)).abs()
}

/// `resolveLocationCollision(inst, location, occupiedPositions)`: one DBU right until the spot is
/// free; taken, and the instance placed there.
fn resolve_location_collision(d: &mut dyn ClockDesign, inst: &str, at: (i32, i32), occupied: &mut BTreeSet<(i32, i32)>) -> Res<()> {
    let mut loc = at;
    while occupied.contains(&loc) {
        loc.0 += 1;
    }
    occupied.insert(loc);
    d.place(inst, loc)
}

/// `clockGateCells(gate)`: the cells of the gate's equivalence class (the resizer's
/// `equivCells`, regardless of its sizing limits) that are not dont_use, have the gate master's
/// site, and — when the gate's cell has one — its user function class. (The resizer's
/// `matchCellFootprint` is off: cts never sets it.) Empty when the cell has no class.
pub fn clock_gate_cells(d: &dyn ClockDesign, gate: &str) -> Res<Vec<String>> {
    let master = d.inst_master(gate);
    let Some(cell) = d.liberty_cell(&master) else { return Ok(Vec::new()) };
    let ufc = cell.user_function_class.clone();
    let site = d.master_site(&master);
    let mut out = Vec::new();
    for equiv in d.equiv_cells(&master)? {
        if !d.has_master_named(&equiv) || d.resizer_dont_use_cell(&equiv) || d.master_site(&equiv) != site {
            continue;
        }
        if !ufc.is_empty() && d.liberty_cell(&equiv).is_none_or(|c| c.user_function_class != ufc) {
            continue;
        }
        out.push(equiv);
    }
    Ok(out)
}

/// `Resizer::bufferDriveResistance`: the buffer's output port drive resistance.
fn buffer_drive_resistance(cell: &Cell) -> f32 {
    cell.buffer_ports().map_or(0.0, |(_, out)| cell.drive_resistance(&out.name))
}

/// `Resizer::cellDriveResistance`: the first output port's drive resistance (0 without one).
fn cell_drive_resistance(cell: &Cell) -> f32 {
    cell.ports.iter().find(|p| p.direction == Direction::Output).map_or(0.0, |p| cell.drive_resistance(&p.name))
}

/// `getInputPinCap(iterm)`: the liberty port's capacitance, 0 without a cell or port.
fn input_pin_cap(d: &dyn ClockDesign, t: &ITerm) -> f32 {
    d.liberty_cell(&d.inst_master(&t.0)).and_then(|c| c.ports.iter().find(|p| p.name == t.1)).map_or(0.0, crate::write::port_cap)
}

/// `resizeClockGateSinks()`: each clock gate sink sized to the smallest equivalent cell whose drive
/// resistance on its cluster matches the sink buffer's on a full cluster — in the sink buffer's VT
/// when some candidate has it, else the gate's own; the strongest when none is strong enough.
/// CTS-0232 counts the gates changed. Nothing (no line) with no gate sink or no sink buffer.
///
/// 🔑 The VT is compared as the resizer's `cellVTType` compares masters: by their set of IMPLANT
/// layers (equal sets, equal index), so the order the indices were handed out does not matter.
pub fn resize_clock_gate_sinks(d: &mut dyn ClockDesign, log: &mut Log, s: &Setup, f: &Found) -> Res<()> {
    let g = &s.gate;
    let sink_cell = d.liberty_cell(&g.sink_buffer).filter(|c| d.has_master_named(&g.sink_buffer) && c.is_buffer()).cloned();
    let Some(sink_cell) = sink_cell else { return Ok(()) };
    if f.clock_gate_sinks.is_empty() {
        return Ok(());
    }
    let sink_res = f64::from(buffer_drive_resistance(&sink_cell));
    let sink_vt = d.master_vt(&g.sink_buffer);
    let wire_cap_per_dbu = g.wire_clk_cap / (f64::from(g.dbu) * 1e6);
    let full_span = g.max_diameter * f64::from(g.dbu);
    let mut resized = 0;
    for gate in &f.clock_gate_sinks {
        let master = d.inst_master(gate);
        let Some(cell) = d.liberty_cell(&master).cloned() else { continue };
        if d.inst_is_do_not_touch(gate) || d.inst_is_fixed(gate) {
            continue;
        }
        let Some(out) = d.inst_first_output(gate) else { return refuse(format!("clock gate sink {gate}: no output")) };
        let Some(net) = d.iterm_net(&out) else { return refuse(format!("clock gate sink {gate}: output on no net")) };
        let mut pin_cap = 0.0f64;
        let mut b = Rect::merge_init();
        let terms = d.net_iterms(&net);
        for t in &terms {
            b.merge(d.iterm_position(t));
            if *t != out {
                pin_cap += f64::from(input_pin_cap(d, t));
            }
        }
        let loads = terms.len() as f64 - 1.0;
        let load_cap = pin_cap + wire_cap_per_dbu * (b.dx() + b.dy()) as f64;
        let full_cap = f64::from(g.sink_clustering_size) * pin_cap / loads + wire_cap_per_dbu * full_span;
        let target_res = sink_res * full_cap / load_cap;
        let candidates = clock_gate_cells(d, gate)?;
        let vt = if candidates.iter().any(|c| d.master_vt(c) == sink_vt) { sink_vt.clone() } else { d.master_vt(&master) };
        let (mut best, mut best_area): (Option<String>, i64) = (None, 0);
        let (mut strongest, mut strongest_res): (Option<String>, f32) = (None, 0.0);
        for c in &candidates {
            if d.master_vt(c) != vt {
                continue;
            }
            let Some(lc) = d.liberty_cell(c) else { continue };
            let res = cell_drive_resistance(lc);
            let area = d.master_area(c);
            if strongest.is_none() || res < strongest_res {
                strongest = Some(c.clone());
                strongest_res = res;
            }
            if f64::from(res) <= target_res && (best.is_none() || area < best_area) {
                best = Some(c.clone());
                best_area = area;
            }
        }
        let best = best.or(strongest);
        if let Some(b) = best {
            if b != cell.name && d.replace_cell(gate, &b)? {
                resized += 1;
            }
        }
    }
    log.info("CTS", 232, format!("Resized {resized} of {} clock gate sinks to drive like {}.", f.clock_gate_sinks.len(), sink_cell.name));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn g(size: u32, diameter: f64) -> GateSetup {
        GateSetup { sink_clustering: true, sink_clustering_size: size, max_diameter: diameter, dbu: 1000, ..GateSetup::default() }
    }

    fn pins(at: &[(i32, i32)]) -> ClockPins {
        at.iter().enumerate().map(|(i, &p)| (p, (format!("r{i}"), "CK".to_string()))).collect()
    }

    // Rule (fitsSinkCluster): the count is at most the cluster size AND the half perimeter is at
    // most the max diameter in DBU — both inclusive.
    #[test]
    fn a_cluster_fits_up_to_its_size_and_diameter_inclusive() {
        let mut b = Rect::merge_init();
        b.merge((0, 0));
        b.merge((30_000, 20_000));
        assert!(fits_sink_cluster(&g(4, 50.0), 4, &b));
        assert!(!fits_sink_cluster(&g(4, 50.0), 5, &b));
        assert!(!fits_sink_cluster(&g(4, 49.999), 4, &b));
    }

    // Rule (partitionClockPins): a todo STACK — the upper half pushed last is split first, so the
    // parts come out upper half first; the halving is along the longer side.
    #[test]
    fn parts_come_upper_half_first_along_the_longer_side() {
        let mut p = pins(&[(0, 0), (10_000, 0), (20_000, 0), (30_000, 0)]);
        let parts = partition_clock_pins(&mut p, &g(2, 50.0));
        assert_eq!(parts.iter().map(|x| (x.begin, x.end)).collect::<Vec<_>>(), vec![(2, 4), (0, 2)]);
        // Along x: the lower half holds the two smallest x.
        let mut low: Vec<i32> = p[0..2].iter().map(|x| x.0 .0).collect();
        low.sort();
        assert_eq!(low, vec![0, 10_000]);
    }

    // Rule: only a cluster size of 0 rejects a single pin, and then there are no parts at all.
    #[test]
    fn a_size_of_zero_gives_no_parts() {
        let mut p = pins(&[(0, 0), (1, 0)]);
        assert!(partition_clock_pins(&mut p, &g(0, 50.0)).is_empty());
    }

    // Rule: a part that fits as a whole is not split, whatever the halving would give.
    #[test]
    fn a_fitting_set_is_one_part() {
        let mut p = pins(&[(0, 0), (1000, 0), (2000, 0)]);
        let parts = partition_clock_pins(&mut p, &g(20, 50.0));
        assert_eq!(parts.len(), 1);
        assert_eq!((parts[0].begin, parts[0].end), (0, 3));
        assert_eq!(parts[0].bbox, Rect { xlo: 0, ylo: 0, xhi: 2000, yhi: 0 });
    }

    // Rule (Rect::center): integer halves of the corner sums.
    #[test]
    fn a_box_centre_is_the_integer_half() {
        let mut b = Rect::merge_init();
        b.merge((1, 1));
        b.merge((4, 2));
        assert_eq!(b.center(), (2, 1));
    }
}
