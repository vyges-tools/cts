// SPDX-License-Identifier: Apache-2.0
//! `vyges-cts <job.json>`: replays a job's steps — the commands the reference ran before
//! `clock_tree_synthesis` (`read_db`, `read_liberty`, `set_wire_rc`, `set_dont_use`,
//! `set_cts_config`, `set_debug_level`, `read_sdc`), then the command — and prints the run's
//! output lines as JSON: `{"lines": [...], "stop": null | "error CTS-0074" | "refused: …",
//! "outcome": "no_clock_nets" | "discovered"}`.

use serde_json::{json, Value};
use std::collections::{BTreeSet, HashMap, HashSet};
use vyges_cts::buffers::BufferLibs;
use vyges_cts::discovery::{ClockDesign, ITerm, Pin, SdcClock};
use vyges_cts::log::{Log, Res, Stop};
use vyges_cts::options::Options;
use vyges_cts::run::{Design, Outcome};
use vyges_opendb::Db;
use vyges_sta::liberty::{Cell, Library};

thread_local! {
    static LUT: vyges_stt::flute::lut::Lut = vyges_stt::flute::lut::load_tables(vyges_stt::flute::lut::MAX_LUT_DEGREE).expect("flute tables");
}

/// Every LEF master: its site and the IMPLANT layers among its obstructions (the resizer's view).
fn rsz_masters(db: &Db) -> Res<std::collections::BTreeMap<String, vyges_rsz::preamble::Master>> {
    let e = |e: vyges_opendb::Error| Stop::Refused(format!("database: {e}"));
    let mut out = std::collections::BTreeMap::new();
    let mut layer_type: std::collections::BTreeMap<i64, (String, String)> = std::collections::BTreeMap::new();
    for i in 0..db.num_masters().map_err(e)? {
        let name = db.nth_master_name(i).map_err(e)?;
        let mut implant_obs = Vec::new();
        for (layer, ..) in db.master_obstruction_boxes(&name).map_err(e)? {
            let (lname, ltype) = layer_type.entry(layer).or_insert_with(|| {
                let lname = db.layer_name_by_number(layer);
                let ltype = db.layer_get_type(&lname).unwrap_or_default();
                (lname, ltype)
            });
            if ltype.eq_ignore_ascii_case("IMPLANT") && !implant_obs.contains(lname) {
                implant_obs.push(lname.clone());
            }
        }
        let (width, height) = (db.master_get_width(&name), db.master_get_height(&name));
        let area = i64::from(width) * i64::from(height);
        out.insert(name.clone(), vyges_rsz::preamble::Master { site: db.master_get_site(&name), area, width, height, is_core: db.master_is_core(&name), logic_std: db.master_get_type(&name).map_err(e)? == "CORE", implant_obs });
    }
    Ok(out)
}

/// A `get_lib_cells` glob: `*` and `?`.
fn glob_match(pat: &str, s: &str) -> bool {
    let (p, t): (Vec<char>, Vec<char>) = (pat.chars().collect(), s.chars().collect());
    let (mut pi, mut ti, mut star, mut mark) = (0usize, 0usize, None::<usize>, 0usize);
    while ti < t.len() {
        if pi < p.len() && (p[pi] == '?' || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == '*' {
            star = Some(pi);
            mark = ti;
            pi += 1;
        } else if let Some(sp) = star {
            pi = sp + 1;
            mark += 1;
            ti = mark;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == '*' {
        pi += 1;
    }
    pi == p.len()
}

fn split_iterm(s: &str) -> ITerm {
    let (i, p) = s.rsplit_once('/').unwrap_or(("", s));
    (i.to_string(), p.to_string())
}

fn some(s: String) -> Option<String> {
    (!s.is_empty()).then_some(s)
}

/// One mode's `Sdc` fanout limits.
#[derive(Clone, Debug, Default)]
struct FanoutLimits {
    /// `set_max_fanout V [current_design]` (`Sdc::fanoutLimit(top cell)`).
    design: Option<f32>,
    /// `set_max_fanout` on a cell (`Sdc::setFanoutLimit(Cell*)`): the last value given.
    cells: HashMap<String, f32>,
}

/// `getBufferFanoutLimit`'s per-mode step, the pin's rule (upstream 1202091e44, unchanged
/// 4155ac31..a6e7f507): the tightest limit any mode states; before the pin only the command
/// mode's was read. `None` when no mode states one.
fn tightest_across_modes(limits: impl Iterator<Item = Option<f32>>) -> Option<i32> {
    limits.flatten().map(|f| f as i32).min()
}

struct CliDesign {
    db: Db,
    libs: Vec<Library>,
    /// Each library's `read_liberty` path, parallel to `libs`.
    lib_paths: Vec<String>,
    /// `define_scene`: each scene's name and its libraries (indices into `libs`), in definition
    /// order (the timer's `scenes()`); empty when the script defines none.
    scenes: Vec<(String, Vec<usize>)>,
    /// `set_scene`: the command scene (an index into `scenes`).
    cmd_scene: Option<usize>,
    /// The scene commands as given (`define_scene` name and libraries; `set_scene` with an empty
    /// name), replayed into the resizer's own scene model for the resizer steps cts runs.
    scene_cmds: Vec<(String, Vec<String>)>,
    rc: vyges_est::rc::Rc,
    tech: String,
    clocks: Vec<SdcClock>,
    /// `set_mode`: each mode's name and its SDC clocks, in creation order (the timer's `modes()`);
    /// empty when the script never sets a mode. `cur_mode` indexes the command mode.
    modes: Vec<(String, Vec<SdcClock>)>,
    cur_mode: Option<usize>,
    dont_use: BTreeSet<String>,
    /// `set_dont_use` alone (the resizer adds the liberty's own).
    set_dont_use: BTreeSet<String>,
    /// `set_routing_alpha` was given (not modelled for the Steiner trees).
    routing_alpha_set: bool,
    /// set_cts_config's clock buffer string or footprint (findBuffers' clock test reads it).
    clock_pattern: vyges_rsz::preamble::ClockPattern,
    masters: HashSet<String>,
    /// `dbNet` ids by name (the block's net order), read from the database when first asked after
    /// a [`CliDesign::refresh`] ([`CliDesign::net_ids`]), not at every refresh.
    net_ids: std::cell::OnceCell<HashMap<String, u32>>,
    /// The resizer's equivalence classes (`makeEquivCells`), made when first asked after the
    /// last library read (the clock gate sinks ask them for every candidate gate).
    equiv: std::cell::OnceCell<vyges_rsz::sizing::EquivCells>,
    bterms: HashSet<String>,
    /// The SDC has `set_max_fanout` on something other than the design (not modelled).
    sdc_max_fanout: bool,
    /// The fanout limits of the default mode (the SDC read before any `set_mode`).
    default_fanout: FanoutLimits,
    /// Each mode's fanout limits, parallel to `modes`.
    mode_fanout: Vec<FanoutLimits>,
    /// The liberty clock data the estimator and the constant propagation read.
    liberty: vyges_est::liberty::LibertyClocks,
    /// The constraints as read.
    sdc: Option<vyges_loom::sdc::Sdc>,
    /// The clock arrivals on the written design (timed when first asked): per pin, each max path of
    /// a rising clock edge in the search's order, with the net its clock path starts on.
    clock_arrivals: Option<HashMap<String, Vec<(f32, String)>>>,
    /// The timer state `repair_clock_nets` left: the first scene's placement parasitics (every net
    /// current) and the simulation's constants, for the latency balancer while the design is as
    /// the repair left it ([`CliDesign::refresh`] lets it go).
    held_timing: Option<HeldTiming>,
    /// The SDC (its path) whose `set_case_analysis` / `set_logic_*` values are not yet checked
    /// against the clock network: checked when first needed, not at `read_sdc`
    /// ([`CliDesign::check_constants_off_clock`]).
    constant_check: Option<String>,
}

impl CliDesign {
    fn empty() -> CliDesign {
        CliDesign { db: Db::new(), libs: Vec::new(), lib_paths: Vec::new(), scenes: Vec::new(), cmd_scene: None, scene_cmds: Vec::new(), rc: vyges_est::rc::Rc::new(), tech: String::new(), clocks: Vec::new(), modes: Vec::new(), cur_mode: None, dont_use: BTreeSet::new(), set_dont_use: BTreeSet::new(), routing_alpha_set: false, clock_pattern: Default::default(), masters: HashSet::new(), net_ids: std::cell::OnceCell::from(HashMap::new()), equiv: std::cell::OnceCell::new(), bterms: HashSet::new(), sdc_max_fanout: false, default_fanout: FanoutLimits::default(), mode_fanout: Vec::new(), liberty: vyges_est::liberty::LibertyClocks::default(), sdc: None, clock_arrivals: None, held_timing: None, constant_check: None }
    }

    /// `define_scene name [-mode m] -liberty {libs}`: a scene of libraries already read, named by
    /// their file as read or their library name. A scene of the same name is redefined in place.
    fn define_scene(&mut self, args: &[String]) -> Res<()> {
        let mut name = None;
        let mut libs = None;
        let mut i = 0;
        while i < args.len() {
            match args[i].as_str() {
                "-liberty" | "-mode" if i + 1 < args.len() => {
                    // `-mode`: the scene's mode; cts builds the clocks of every mode, so it is not read.
                    if args[i] == "-liberty" {
                        libs = Some(args[i + 1].clone());
                    }
                    i += 2;
                }
                a if a.starts_with('-') => return vyges_cts::log::refuse(format!("define_scene {a}: not modelled")),
                a => {
                    if name.replace(a.to_string()).is_some() {
                        return vyges_cts::log::refuse(format!("define_scene {}: one scene name", args.join(" ")));
                    }
                    i += 1;
                }
            }
        }
        let (Some(name), Some(libs)) = (name, libs) else { return vyges_cts::log::refuse(format!("define_scene {}: needs a name and -liberty", args.join(" "))) };
        let mut ix = Vec::new();
        for w in libs.split_whitespace() {
            let Some(k) = (0..self.libs.len()).find(|&k| self.lib_paths[k] == w || self.libs[k].name == w) else {
                return vyges_cts::log::refuse(format!("define_scene {name} -liberty {w}: not a library read before it (not modelled)"));
            };
            ix.push(k);
        }
        if self.scenes.iter().any(|(n, _)| *n == name) {
            return vyges_cts::log::refuse(format!("define_scene {name}: a scene defined twice is not modelled"));
        }
        self.scene_cmds.push((name.clone(), libs.split_whitespace().map(String::from).collect()));
        self.scenes.push((name, ix));
        let r = self.rsz_libs_checked()?;
        self.rc.define_corners(&r.scenes);
        Ok(())
    }

    /// The resizer's scene model, replayed from the reads and the scene commands.
    fn rsz_libs_checked(&self) -> Res<vyges_rsz::preamble::Libs> {
        let mut r = vyges_rsz::preamble::Libs { libs: self.libs.clone(), lib_files: self.lib_paths.clone(), ..Default::default() };
        for (name, args) in &self.scene_cmds {
            if name.is_empty() {
                r.set_scene(&args[0]).map_err(Stop::Refused)?;
            } else {
                r.define_scene(name, args).map_err(Stop::Refused)?;
                // Informational, as in the resizer's own job: a scene it cannot align to the link
                // scene's library order keeps its own graph.
                let _ = r.align_scene_order();
            }
        }
        Ok(r)
    }

    /// The libraries as the resizer steps cts runs read them: the link libraries alone with no
    /// scene defined, else every scene as the resizer's `define_scene` makes it (its
    /// `findMaxWireLength` times each buffer in every scene and keeps the largest delay; its
    /// initial bracket is the LINK cell's drive resistance). Witnessed: with typ, slow and fast
    /// scenes in any order every buffer's length is the slow library's to the bracket's 1%, and
    /// the per-scene loop repeats the same lengths.
    fn rsz_libs(&self) -> vyges_rsz::preamble::Libs {
        if self.scenes.is_empty() {
            vyges_rsz::preamble::Libs { libs: self.libs.clone(), scenes: Vec::new(), scene_libs: Vec::new(), link_scene: None, ..Default::default() }
        } else {
            // checked when each scene was defined
            self.rsz_libs_checked().unwrap_or_default()
        }
    }

    /// Several scenes, as clock_tree_synthesis reads them. TritonCTS times and characterises in
    /// the FIRST scene (`TechChar` rebuilds `scenes()` in its own timer and characterises in the
    /// first; the latency balancer takes a sink's first max path in `VertexPathIterator` order),
    /// while the network's cells (buffer choice, pin caps, `computeBufferDelay`'s ports) are the
    /// link cells: the first library read that has the cell. `computeBufferDelay` loops every
    /// scene, but `timingArcSets(from, to)` is keyed by the LINK cell's ports, so only a scene whose
    /// cell is the link cell itself adds an arc: its result is the link cell's. Wire RC is read in
    /// the command scene (`cmdScene()`), the same in all unless `-corner` gives one.
    /// ⟹ Modelled when, for every cell, the first scene's cell (the last of its libraries with
    /// that name, as `makeSceneMap` leaves it) is the link cell; the run then is the link
    /// libraries' run, whatever the command scene.
    fn scenes_modelled(&self) -> Res<()> {
        let Some((first, ix)) = self.scenes.first() else { return Ok(()) };
        for (k, lib) in self.libs.iter().enumerate() {
            for cell in lib.cells.keys() {
                let link = self.libs.iter().position(|l| l.cells.contains_key(cell)).unwrap_or(k);
                if let Some(&scene_lib) = ix.iter().rev().find(|&&j| self.libs[j].cells.contains_key(cell)) {
                    if scene_lib != link {
                        return vyges_cts::log::refuse(format!(
                            "scene {first}: cell {cell} is characterised from {} but linked from {} (a first scene whose library is not the link library): not modelled",
                            self.lib_paths[scene_lib], self.lib_paths[link]
                        ));
                    }
                }
            }
        }
        Ok(())
    }

    /// The deferred constant-on-clock check of the constraints as read (see `constant_check`).
    /// Reference rule (OpenSTA): `set_case_analysis` / `set_logic_*` only record the value; the
    /// simulation runs when a search first needs it (`Sim` is computed once per netlist state,
    /// `ensureConstantsPropagated`), so `read_sdc` simulates nothing. Ours ran two simulations and a
    /// clock walk at `read_sdc` and the repair setup ran them again after the trees. The check now
    /// runs once: in the repair setup (on its shared simulation and walk), else before the
    /// latency balancer's arrivals, else before the command's result is reported, and for
    /// constraints a later `read_sdc` replaces. A constant that reaches a clock net before the
    /// trees reaches one after them (the tree's buffers carry it), so the refusals are the same.
    fn check_constants_off_clock(&mut self) -> Res<()> {
        let Some(path) = self.constant_check.take() else { return Ok(()) };
        let Some(s) = self.sdc.as_ref() else { return Ok(()) };
        use vyges_rsz::env::{constant_values_sdc, constants_off_clock_networks, sdc_constraints};
        let refused = |e: String| Stop::Refused(format!("{path}: {e}"));
        let c = sdc_constraints(s, &self.db).map_err(refused)?;
        let with = constant_values_sdc(&self.db, &self.liberty, Some(s)).map_err(refused)?;
        let sources: Vec<String> = s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect();
        constants_off_clock_networks(&self.db, &self.liberty, &sources, &c, &with).map_err(refused)
    }

    fn refresh(&mut self) {
        self.held_timing = None;
        self.masters = (0..self.db.num_masters().unwrap_or(0)).filter_map(|i| self.db.nth_master_name(i).ok()).collect();
        // 🔑 read when first asked, not here: the latency balancer refreshes after every delay
        // buffer and asks for no net id in between, and each read lists every net of the block.
        // Everything that edits the net list without a refresh reads it first ([`Self::net_ids_mut`]),
        // so the map is the one an immediate read would give.
        self.net_ids = std::cell::OnceCell::new();
        self.bterms = self.db.block_get_b_terms().into_iter().collect();
        if std::env::var_os("VYGES_CTS_EAGER_NET_IDS").is_some() {
            self.net_ids();
        }
    }

    /// The block's `dbNet` ids by name, read from the database once per [`Self::refresh`].
    fn net_ids(&self) -> &HashMap<String, u32> {
        self.net_ids.get_or_init(|| net_ids_of(self.db.block_get_nets()))
    }

    /// [`Self::net_ids`], to edit with the database.
    fn net_ids_mut(&mut self) -> &mut HashMap<String, u32> {
        self.net_ids();
        self.net_ids.get_mut().expect("read just above")
    }
}

/// Each net's id: its place in the block's net order.
fn net_ids_of(nets: Vec<String>) -> HashMap<String, u32> {
    nets.into_iter().enumerate().map(|(i, n)| (n, i as u32)).collect()
}

impl BufferLibs for CliDesign {
    fn libraries(&self) -> &[Library] {
        &self.libs
    }
    fn has_master(&self, name: &str) -> bool {
        self.masters.contains(name)
    }
    fn liberty_cell(&self, name: &str) -> Option<&Cell> {
        self.libs.iter().find_map(|l| l.cells.get(name))
    }
    fn lef_clock_input(&self, master: &str) -> Option<String> {
        self.db.master_get_m_terms(master).into_iter().find(|t| self.db.mterm_get_io_type(master, t) == "INPUT" && self.db.mterm_get_sig_type(master, t) == "CLOCK")
    }
    fn resizer_dont_use(&self, cell: &str) -> bool {
        self.dont_use.contains(cell)
    }
}

impl ClockDesign for CliDesign {
    fn net_id(&self, net: &str) -> u32 {
        self.net_ids().get(net).copied().unwrap_or(u32::MAX)
    }
    fn net_iterms(&self, net: &str) -> Vec<ITerm> {
        self.db.net_get_i_terms(net).iter().map(|s| split_iterm(s)).collect()
    }
    fn net_bterms(&self, net: &str) -> Vec<String> {
        self.db.net_get_b_terms(net)
    }
    fn net_is_special(&self, net: &str) -> bool {
        self.db.net_is_special(net)
    }
    fn net_first_output(&self, net: &str) -> Option<ITerm> {
        some(self.db.net_get_first_output(net)).map(|s| split_iterm(&s))
    }
    fn net_first_bterm(&self, net: &str) -> Option<String> {
        some(self.db.net_get1st_b_term(net))
    }
    fn iterm_is_input_signal(&self, t: &ITerm, io: bool) -> bool {
        self.db.iterm_is_input_signal(&t.0, &t.1, io)
    }
    fn iterm_is_output_signal(&self, t: &ITerm, _io: bool) -> bool {
        self.db.iterm_is_output_signal(&t.0, &t.1)
    }
    fn iterm_net(&self, t: &ITerm) -> Option<String> {
        some(self.db.iterm_get_net(&t.0, &t.1))
    }
    fn bterm_net(&self, port: &str) -> Option<String> {
        some(self.db.bterm_get_net(port))
    }
    fn bterm_is_input(&self, port: &str) -> bool {
        self.db.bterm_get_io_type(port) == "INPUT"
    }
    fn bterm_is_inout(&self, port: &str) -> bool {
        self.db.bterm_get_io_type(port) == "INOUT"
    }
    fn inst_iterms(&self, inst: &str) -> Vec<ITerm> {
        self.db.inst_get_i_terms(inst).iter().map(|s| split_iterm(s)).collect()
    }
    fn inst_master(&self, inst: &str) -> String {
        self.db.inst_get_master(inst)
    }
    fn inst_is_block(&self, inst: &str) -> bool {
        self.db.inst_is_block(inst)
    }
    fn inst_is_placed(&self, inst: &str) -> bool {
        self.db.inst_is_placed(inst)
    }
    fn inst_is_fixed(&self, inst: &str) -> bool {
        self.db.inst_is_fixed(inst)
    }
    fn inst_is_pad(&self, inst: &str) -> bool {
        self.db.inst_is_pad(inst)
    }
    fn inst_is_timing_source(&self, inst: &str) -> bool {
        self.db.inst_get_source_type(inst) == "TIMING"
    }
    fn liberty_cell(&self, master: &str) -> Option<&Cell> {
        BufferLibs::liberty_cell(self, master)
    }
    fn iterm_avg_xy(&self, t: &ITerm) -> Option<(i32, i32)> {
        self.db.iterm_avg_xy(&t.0, &t.1)
    }
    fn inst_locations(&self) -> Vec<(i32, i32)> {
        self.db.block_get_insts().iter().map(|i| (self.db.inst_get_location_x(i), self.db.inst_get_location_y(i))).collect()
    }
    fn has_hierarchy(&self) -> bool {
        self.db.has_hierarchy()
    }
    fn steiner_tree(&self, net: &str, xs: &[i32], ys: &[i32], drvr: usize) -> Res<vyges_stt::Tree> {
        if self.routing_alpha_set {
            return vyges_cts::log::refuse("set_routing_alpha: the Steiner builder's alpha is not modelled");
        }
        // The builder's default alpha.
        LUT.with(|lut| vyges_stt::make_steiner_tree(lut, xs, ys, drvr, 0.3).0).ok_or_else(|| Stop::Refused(format!("net {net}: no Steiner tree")))
    }
    fn make_clock_net(&mut self, name: &str) -> Res<String> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("clock net {name}: {e}"));
        let name = self.db.make_new_net_name(name, "IF_NEEDED").map_err(e)?;
        self.db.create_net(&name).map_err(e)?;
        self.db.net_set_sig_type(&name, "CLOCK").map_err(e)?;
        self.refresh();
        Ok(name)
    }
    fn make_clone(&mut self, gater: &str, name: &str, net: &str) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("clone {name}: {e}"));
        let master = self.db.inst_get_master(gater);
        self.db.create_inst(&master, name).map_err(e)?;
        self.db.inst_set_source_type(name, "TIMING").map_err(e)?;
        for t in self.inst_iterms(name) {
            if self.iterm_is_input_signal(&t, true) {
                if let Some(n) = some(self.db.iterm_get_net(gater, &t.1)) {
                    self.db.connect(&t.0, &t.1, &n).map_err(e)?;
                }
            } else if self.iterm_is_output_signal(&t, true) {
                self.db.connect(&t.0, &t.1, net).map_err(e)?;
            }
        }
        self.refresh();
        Ok(())
    }
    fn reconnect(&mut self, t: &ITerm, net: &str) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("{}/{}: {e}", t.0, t.1));
        self.db.disconnect(&t.0, &t.1).map_err(e)?;
        self.db.connect(&t.0, &t.1, net).map_err(e)
    }
    fn place(&mut self, inst: &str, at: (i32, i32)) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("{inst}: {e}"));
        self.db.set_inst_location(inst, at.0, at.1).map_err(e)?;
        self.db.inst_set_placement_status(inst, "PLACED").map_err(e)
    }
    fn inst_is_do_not_touch(&self, inst: &str) -> bool {
        self.db.inst_is_do_not_touch(inst)
    }
    fn net_is_do_not_touch(&self, net: &str) -> bool {
        self.db.net_is_do_not_touch(net)
    }
    fn inst_location(&self, inst: &str) -> (i32, i32) {
        self.db.inst_location(inst)
    }
    fn inst_first_output(&self, inst: &str) -> Option<ITerm> {
        // odb names the terminal `inst/pin`.
        some(self.db.inst_get_first_output(inst)).map(|n| (inst.to_string(), n.strip_prefix(&format!("{inst}/")).map(String::from).unwrap_or(n)))
    }
    fn iterm_position(&self, t: &ITerm) -> (i32, i32) {
        // `computeITermPosition`: the mean of the non-via shape centres, in int.
        let (mut x, mut y, mut n) = (0i32, 0i32, 0i32);
        for (x0, y0, x1, y1) in self.db.iterm_shape_boxes(&t.0, &t.1) {
            x += x0 + (x1 - x0) / 2;
            y += y0 + (y1 - y0) / 2;
            n += 1;
        }
        if n > 0 {
            (x / n, y / n)
        } else {
            (0, 0)
        }
    }
    fn equiv_cells(&self, master: &str) -> Res<Vec<String>> {
        let eq = self.equiv.get_or_init(|| vyges_rsz::sizing::make_equiv_cells(&self.rsz_libs()));
        if eq.undecided.contains(master) {
            return vyges_cts::log::refuse(format!("{master}: its equivalent cells need a sequential, statetable or timing-arc comparison, which is not modelled"));
        }
        Ok(eq.class_of.get(master).map_or_else(Vec::new, |&k| eq.classes[k].clone()))
    }
    fn has_master_named(&self, name: &str) -> bool {
        self.masters.contains(name)
    }
    fn resizer_dont_use_cell(&self, cell: &str) -> bool {
        self.dont_use.contains(cell)
    }
    fn master_site(&self, master: &str) -> String {
        self.db.master_get_site(master)
    }
    fn master_area(&self, master: &str) -> i64 {
        self.db.master_get_area(master)
    }
    fn master_vt(&self, master: &str) -> Vec<String> {
        // `cellVTType`'s key: the master's IMPLANT obstruction layers, sorted, each once.
        let mut l: Vec<String> = Vec::new();
        for (layer, ..) in self.db.master_obstruction_boxes(master).unwrap_or_default() {
            let lname = self.db.layer_name_by_number(layer);
            if self.db.layer_get_type(&lname).unwrap_or_default().eq_ignore_ascii_case("IMPLANT") {
                l.push(lname);
            }
        }
        l.sort();
        l.dedup();
        l
    }
    fn inst_local_name(&self, inst: &str) -> String {
        if !self.db.has_hierarchy() {
            return inst.to_string();
        }
        // `dbNetwork::name`: the full name less its module's path; else less any parent prefix.
        let prefix = self.db.module_get_hierarchical_name(&self.db.inst_get_module(inst));
        match inst.strip_prefix(&format!("{prefix}/")) {
            Some(local) if !prefix.is_empty() => local.to_string(),
            _ if self.db.module_get_mod_inst(&self.db.inst_get_module(inst)).is_empty() => inst.to_string(),
            _ => inst.rsplit_once('/').map_or(inst, |(_, l)| l).to_string(),
        }
    }
    fn make_net_beside(&mut self, owner: &str, base: &str, uniquify: &str) -> Res<String> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("net {base}: {e}"));
        let name = self.db.make_new_net_name_beside(owner, base, uniquify).map_err(e)?;
        self.db.create_net(&name).map_err(e)?;
        self.db.net_set_sig_type(&name, "CLOCK").map_err(e)?;
        self.refresh();
        Ok(name)
    }
    fn new_inst_name_beside(&mut self, owner: &str, base: &str, uniquify: &str) -> Res<String> {
        self.db.make_new_inst_name_beside(owner, base, uniquify).map_err(|e| Stop::Refused(format!("instance {base}: {e}")))
    }
    fn make_split_gate(&mut self, gate: &str, name: &str, net: &str) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("clone {name}: {e}"));
        let master = self.db.inst_get_master(gate);
        self.db.create_inst_beside(&master, name, gate).map_err(e)?;
        self.db.inst_set_source_type(name, "TIMING").map_err(e)?;
        for t in self.inst_iterms(name) {
            if self.iterm_is_input_signal(&t, true) {
                if let Some(n) = some(self.db.iterm_get_net(gate, &t.1)) {
                    self.db.connect(&t.0, &t.1, &n).map_err(e)?;
                    self.db.connect_mod_net_of(&t.0, &t.1, gate, &t.1).map_err(e)?;
                }
            } else if self.iterm_is_output_signal(&t, true) {
                self.db.connect(&t.0, &t.1, net).map_err(e)?;
            }
        }
        self.refresh();
        Ok(())
    }
    fn move_sink_to_clone(&mut self, sink: &ITerm, clone: &str) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("{}/{}: {e}", sink.0, sink.1));
        let out = self.inst_first_output(clone).ok_or_else(|| Stop::Refused(format!("{clone}: no output")))?;
        let net = some(self.db.iterm_get_net(&out.0, &out.1)).ok_or_else(|| Stop::Refused(format!("{clone}: output on no net")))?;
        self.db.disconnect(&sink.0, &sink.1).map_err(e)?;
        self.db.connect(&sink.0, &sink.1, &net).map_err(e)?;
        if !self.db.same_owning_module(&sink.0, clone).map_err(e)? {
            self.net_ids_mut();
            self.db.hierarchical_connect(&out.0, &out.1, &sink.0, &sink.1, &net).map_err(e)?;
        }
        self.refresh();
        Ok(())
    }
    fn replace_cell(&mut self, inst: &str, master: &str) -> Res<bool> {
        let changed = self.db.swap_master(inst, master).map_err(|e| Stop::Refused(format!("{inst}: {e}")))?;
        self.refresh();
        Ok(changed)
    }
    fn fork_register_net(&mut self, net: &str, sinks: &[ITerm], root_buffer: &str, top_buffer: &str) -> Res<String> {
        // The reference asks each net's driver module and makes the buffer in their common one, but
        // the new net has no driver yet, so its module is the top, and a null target is the top
        // too: the buffer always lands in the top module, hierarchical design or not
        // (hier_insertion_delay). The connections below are flat.
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("forkRegisterClockNetwork: {e}"));
        let second = format!("{net}_regs");
        self.db.create_net(&second).map_err(e)?;
        self.db.net_set_sig_type(&second, "CLOCK").map_err(e)?;
        for (inst, pin) in sinks {
            self.db.disconnect(inst, pin).map_err(e)?;
            self.db.connect(inst, pin, &second).map_err(e)?;
        }
        self.db.create_inst(root_buffer, top_buffer).map_err(e)?;
        // The new net's terminal bounding box, before the buffer joins it.
        let x = (self.db.net_get_term_b_box_x_min(&second) + self.db.net_get_term_b_box_x_max(&second)) / 2;
        let y = (self.db.net_get_term_b_box_y_min(&second) + self.db.net_get_term_b_box_y_max(&second)) / 2;
        self.db.inst_set_source_type(top_buffer, "TIMING").map_err(e)?;
        self.db.set_inst_location(top_buffer, x, y).map_err(e)?;
        self.db.inst_set_placement_status(top_buffer, "PLACED").map_err(e)?;
        let terms = self.inst_iterms(top_buffer);
        let input = terms.iter().find(|t| self.iterm_is_input_signal(t, true)).cloned();
        let output = terms.iter().find(|t| self.iterm_is_output_signal(t, true)).cloned();
        let (Some(i), Some(o)) = (input, output) else { return vyges_cts::log::refuse(format!("{root_buffer}: no input or output terminal")) };
        self.db.connect(&i.0, &i.1, net).map_err(e)?;
        self.db.connect(&o.0, &o.1, &second).map_err(e)?;
        self.refresh();
        Ok(second)
    }
}

impl vyges_cts::write::TreeDb for CliDesign {
    fn iterm_io_type(&self, t: &ITerm) -> String {
        self.db.iterm_get_io_type(&t.0, &t.1)
    }
    fn net_sig_type(&self, net: &str) -> String {
        self.db.net_get_sig_type(net)
    }
    fn net_iterm_count(&self, net: &str) -> u32 {
        self.db.net_get_i_term_count(net)
    }
    fn net_input_port_xy(&self, net: &str) -> Option<(i32, i32)> {
        let mut at = None;
        for b in self.db.net_get_b_terms(net) {
            if self.db.bterm_get_io_type(&b) != "INPUT" {
                continue;
            }
            for i in 0..self.db.num_bterm_get_b_pins(&b) {
                let s = self.db.bpin_get_placement_status(&b, i);
                if s == "NONE" || s == "UNPLACED" {
                    continue;
                }
                if let Some(&(_, x0, y0, _, _)) = self.db.bpin_layer_boxes(&b, i).ok().as_ref().and_then(|v| v.first()) {
                    at = Some((x0, y0));
                }
                break;
            }
        }
        at
    }
    fn connect(&mut self, t: &ITerm, net: &str) -> Res<()> {
        self.db.connect(&t.0, &t.1, net).map_err(|e| Stop::Refused(format!("connect {}/{} {net}: {e}", t.0, t.1)))
    }
    fn disconnect(&mut self, t: &ITerm) -> Res<()> {
        self.db.disconnect(&t.0, &t.1).map_err(|e| Stop::Refused(format!("disconnect {}/{}: {e}", t.0, t.1)))
    }
    fn create_placed_inst(&mut self, master: &str, name: &str, x: i32, y: i32) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("create {name}: {e}"));
        self.db.create_inst(master, name).map_err(e)?;
        self.db.inst_set_source_type(name, "TIMING").map_err(e)?;
        self.db.set_inst_location(name, x, y).map_err(e)?;
        self.db.inst_set_placement_status(name, "PLACED").map_err(e)
    }
    fn create_placed_inst_beside(&mut self, master: &str, name: &str, x: i32, y: i32, owner: &str) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("create {name}: {e}"));
        self.db.create_inst_beside(master, name, owner).map_err(e)?;
        self.db.inst_set_source_type(name, "TIMING").map_err(e)?;
        self.db.set_inst_location(name, x, y).map_err(e)?;
        self.db.inst_set_placement_status(name, "PLACED").map_err(e)
    }
    fn destroy_pin_mod_net(&mut self, inst: &str, pin: &str) -> Res<bool> {
        self.net_ids_mut();
        self.db.destroy_pin_mod_net(inst, pin).map_err(|e| Stop::Refused(format!("{inst}/{pin}: {e}")))
    }
    fn hierarchical_connect(&mut self, src: &ITerm, dst: &ITerm, name: &str) -> Res<()> {
        self.net_ids_mut();
        self.db.hierarchical_connect(&src.0, &src.1, &dst.0, &dst.1, name).map_err(|e| Stop::Refused(format!("hierarchicalConnect {name}: {e}")))
    }
    fn create_clock_net(&mut self, name: &str) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("create net {name}: {e}"));
        if self.net_ids_mut().contains_key(name) {
            return vyges_cts::log::refuse(format!("net {name} already exists (the reference's create would fail)"));
        }
        self.db.create_net(name).map_err(e)?;
        self.db.net_set_sig_type(name, "CLOCK").map_err(e)?;
        let ids = self.net_ids_mut();
        ids.insert(name.to_string(), ids.len() as u32);
        Ok(())
    }
    fn set_net_clock(&mut self, net: &str) -> Res<()> {
        self.db.net_set_sig_type(net, "CLOCK").map_err(|e| Stop::Refused(format!("{net}: {e}")))
    }
    fn destroy_net(&mut self, net: &str) -> Res<()> {
        self.net_ids_mut();
        self.db.destroy_net(net).map_err(|e| Stop::Refused(format!("destroy {net}: {e}")))?;
        self.net_ids_mut().remove(net);
        Ok(())
    }
    fn destroy_inst(&mut self, inst: &str) -> Res<()> {
        self.db.destroy_inst(inst).map_err(|e| Stop::Refused(format!("destroy {inst}: {e}")))
    }
    fn iterm_avg_xy_logged(&mut self, t: &ITerm) -> (Option<(i32, i32)>, Vec<String>) {
        let (at, text) = self.db.with_captured_logs(|db| db.iterm_avg_xy(&t.0, &t.1));
        (at, text.lines().map(String::from).filter(|l| !l.is_empty()).collect())
    }
    fn liberty_libraries(&self) -> &[Library] {
        &self.libs
    }
    fn routing_layers(&self) -> Vec<(String, i32, i32, bool)> {
        let mut layers: Vec<(i32, String)> = self.db.tech_get_layers().into_iter().map(|l| (self.db.layer_get_routing_level(&l), l)).filter(|(lv, _)| *lv > 0).collect();
        layers.sort_by_key(|(lv, _)| *lv);
        layers.into_iter().map(|(_, l)| (l.clone(), self.db.layer_get_width(&l) as i32, self.db.layer_get_pitch(&l), self.db.layer_is_backside(&l))).collect()
    }
    fn create_ndr(&mut self, name: &str) -> Res<bool> {
        self.db.ndr_create(name).map_err(|e| Stop::Refused(format!("NDR {name}: {e}")))
    }
    fn set_ndr_layer(&mut self, ndr: &str, layer: &str, width: i32, spacing: i32) -> Res<()> {
        let e = |e: vyges_opendb::Error| Stop::Refused(format!("NDR {ndr} {layer}: {e}"));
        if !self.db.ndr_set_layer_width(ndr, layer, width).map_err(e)? || !self.db.ndr_set_layer_spacing(ndr, layer, spacing).map_err(e)? {
            return vyges_cts::log::refuse(format!("NDR {ndr}: no layer {layer}"));
        }
        Ok(())
    }
    fn set_net_ndr(&mut self, net: &str, ndr: &str) -> Res<()> {
        self.db.net_set_non_default_rule(net, ndr).map_err(|e| Stop::Refused(format!("{net} NDR {ndr}: {e}")))
    }
    fn has_master_cell(&self, name: &str) -> bool {
        self.masters.contains(name)
    }
    fn sink_clock_arrival(&mut self, t: &ITerm, top_net: &str) -> Res<Option<f32>> {
        if self.clock_arrivals.is_none() {
            let table = self.clock_arrival_table().map_err(Stop::Refused)?;
            self.clock_arrivals = Some(table);
        }
        let pin = format!("{}/{}", t.0, t.1);
        Ok(self.clock_arrivals.as_ref().expect("timed").get(&pin).and_then(|v| v.iter().find(|(_, net)| net == top_net).map(|(a, _)| *a)))
    }
    fn net_first_bterm_center(&self, net: &str) -> Option<(i32, i32)> {
        let b = self.db.net_get_b_terms(net).into_iter().next()?;
        Some(((self.db.bterm_get_b_box_x_min(&b) + self.db.bterm_get_b_box_x_max(&b)) / 2, (self.db.bterm_get_b_box_y_min(&b) + self.db.bterm_get_b_box_y_max(&b)) / 2))
    }
    fn insert_buffer_before_loads(&mut self, net: &str, loads: &[ITerm], master: &str, loc: (i32, i32), buf_name: &str, net_name: &str) -> Res<String> {
        let name = self.db.insert_buffer_before_loads(Some(net), loads, &[], master, Some(loc), buf_name, Some(net_name), "IF_NEEDED", true).map_err(|e| Stop::Refused(format!("insertBufferBeforeLoads {buf_name}: {e}")))?;
        self.refresh();
        Ok(name)
    }
}

impl CliDesign {
    /// `setAllClocksPropagated` then the latency balancer's `initSta`: the written design timed
    /// with every non-virtual clock propagated, on placement parasitics estimated now; per pin,
    /// each max path of a rising clock edge (in the search's order) and the net its clock path
    /// starts on.
    fn clock_arrival_table(&mut self) -> Result<HashMap<String, Vec<(f32, String)>>, String> {
        use vyges_rsz::env::{master_pins, placement_parasitics_at, port_caps_at, sdc_env, sim_constants_sdc};
        if self.routing_alpha_set {
            return Err("set_routing_alpha before the latency balancer's parasitics: not modelled".into());
        }
        // read_sdc's deferred constant-on-clock check, when no repair ran it
        self.check_constants_off_clock().map_err(|e| match e {
            Stop::Refused(why) => why,
            Stop::Error { tool, id } => format!("{tool}-{id:04}"),
        })?;
        let libs = self.rsz_libs();
        let netlist = vyges_grt::timer::netlist(&self.db);
        let mut s = self.sdc.take().ok_or("the latency balancer without constraints: not modelled")?;
        // Every non-virtual clock propagated, whatever set_propagated_clock named.
        let named = std::mem::take(&mut s.propagated);
        // `[all_inputs]` / `[all_outputs]` delays as the ports they name (the search reads ports).
        vyges_rsz::env::expand_io_delay_ports(&mut s, &netlist);
        // `VYGES_CTS_STAGES`: each step's wall time, one line
        let stages = std::env::var_os("VYGES_CTS_STAGES").is_some();
        let t0 = std::time::Instant::now();
        let mut marks: Vec<(&str, u128)> = Vec::new();
        let mut mark = |name: &'static str| marks.push((name, t0.elapsed().as_millis()));
        let r = (|| -> Result<HashMap<String, Vec<(f32, String)>>, String> {
            let clock_sources: Vec<String> = s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect();
            let mut rc = self.rc.clone();
            rc.sort_clk_and_signal_layers();
            // 🔑 The timer the repair left, when the design is still as it left it: the reference's
            // balancer reads the one `Sta` that `repairClkNets` just updated (`initSta` estimates
            // and simulates nothing), so neither is made again here. Reference rule (OpenROAD
            // `LatencyBalancer::initSta`: `ensureGraph`, `ensureClkNetwork`, `ensureClkArrivals`
            // only). `VYGES_CTS_FRESH_BALANCER` estimates and simulates afresh;
            // `VYGES_CTS_CHECK_HELD` compares the held state with a fresh one.
            let held = self.held_timing.take();
            let fresh = |db: &Db| -> Result<FreshTiming, String> {
                let caps = port_caps_at(None, Some(&s), &libs, &netlist)?;
                let mut par = placement_parasitics_at(db, &rc, &self.liberty, &clock_sources, true, 0.3, 1, &caps)?;
                Ok((std::mem::take(&mut par[0]), sim_constants_sdc(db, &self.liberty, Some(&s))?))
            };
            let (par0, constants) = match held {
                Some(h) => {
                    if std::env::var_os("VYGES_CTS_CHECK_HELD").is_some() {
                        let (fp, fc) = fresh(&self.db)?;
                        check_held(&h, &fp, &fc)?;
                    }
                    (h.parasitics, h.constants)
                }
                None => fresh(&self.db)?,
            };
            mark("parasitics");
            let mut env = sdc_env(&s, &libs, &netlist)?;
            env.constants = constants.into();
            let mpins = master_pins(&self.db)?;
            let mut g = vyges_rsz::repair_design::timer_graph(&libs, 0, &netlist, &env, &mpins).map_err(|e| e.message().to_string())?;
            mark("graph");
            g.find_delays(&par0, None)?;
            mark("delays");
            let time_scale = libs.default_library().ok_or("no liberty library")?.time_scale;
            let rows = clock_arrival_rows(&g, &s, &netlist, time_scale)?;
            mark("arrivals");
            let out = self.arrival_rows_table(rows);
            mark("table");
            Ok(out)
        })();
        if stages {
            eprintln!("VYGCTS|clock_arrival_table|{}", marks.iter().map(|(n, ms)| format!("{n}={ms}")).collect::<Vec<_>>().join("|"));
        }
        s.propagated = named;
        self.sdc = Some(s);
        r
    }
}

impl CliDesign {
    /// [`clock_arrival_rows`] keyed by sink pin, each clock path's start pin replaced by its net.
    fn arrival_rows_table(&self, rows: Vec<(String, f32, String)>) -> HashMap<String, Vec<(f32, String)>> {
        let mut out: HashMap<String, Vec<(f32, String)>> = HashMap::new();
        for (pin, arrival, start) in rows {
            let net = match start.rsplit_once('/') {
                Some((i, p)) => self.db.iterm_get_net(i, p),
                None => self.db.bterm_get_net(&start),
            };
            out.entry(pin).or_default().push((arrival, net));
        }
        out
    }
}

/// The latency balancer's `initSta` reads on a timed graph `g`: per vertex in graph order, each max
/// path of a rising clock edge, as `(vertex, arrival, the clock path's start pin)`.
///
/// `setAllClocksPropagated` after the constraints were read: every real clock propagated (its
/// network latency removed), virtual clocks kept ideal with theirs; the constraints as the mode's
/// timer reads them (uncertainties, exceptions, groups). `s` is the balancer's reading of the SDC
/// (`set_propagated_clock` taken out, `[all_inputs]` / `[all_outputs]` delays as their ports).
fn clock_arrival_rows(g: &vyges_sta::graph::Graph<'_>, s: &vyges_loom::sdc::Sdc, netlist: &vyges_sta::netlist::Netlist, time_scale: f32) -> Result<Vec<(String, f32, String)>, String> {
    let ssdc = vyges_sta::scenes::mode_search_sdc(s, netlist, time_scale, true)?;
    let mut search = vyges_sta::search::Search::in_graph_order(g, &ssdc);
    // `ensureClkArrivals` ("Only clock arrivals at the sinks are read; data arrivals are not"):
    // the clock network searched alone, to the register clock pins (`Search::findClkArrivals`);
    // a sink's paths are the full search's.
    search.find_clk_arrivals()?;
    let mut rows = Vec::new();
    for v in 0..g.vertices.len() {
        for p in &search.paths[v] {
            let (Some(edge), 1) = (p.tag.clk_edge, p.tag.mm) else { continue };
            if edge % 2 != 0 {
                continue;
            }
            // The clock path's start (`PathExpanded::startPath`).
            let (mut sv, mut sp) = (v, p);
            while let Some((pv, pp)) = search.prev_path(sp) {
                (sv, sp) = (pv, pp);
            }
            rows.push((g.vname(v), p.arrival, g.vname(sv)));
        }
    }
    Ok(rows)
}

impl vyges_cts::techchar::CharDesign for CliDesign {
    fn master_height(&self, name: &str) -> i32 {
        self.db.master_get_height(name) as i32
    }
}

impl CliDesign {
    /// `Resizer::repairClkNets` on the written design, with the constraints as read.
    fn repair_clk_nets_with(&mut self, s: &vyges_loom::sdc::Sdc, log: &mut Log, clk_buffers: &[String], max_wire_length: f64, balancer_follows: bool) -> Res<()> {
        use vyges_rsz::env::{constant_values, constants_by_name, constants_off_clock_networks_given, master_pins, no_signal_cap, placement_parasitics_held_scenes, port_caps_at, sdc_constraints, sdc_env};
        use vyges_rsz::odb_design::{net_info, sdc_cap_pins, sdc_port_cap_limits, sizing_limits, CliDesign as RszDesign};
        let refused = |e: String| Stop::Refused(format!("repair_clock_nets: {e}"));
        if self.routing_alpha_set {
            return vyges_cts::log::refuse("set_routing_alpha before repair_clock_nets' parasitics: not modelled");
        }
        let libs = self.rsz_libs();
        let lib0 = libs.default_library().ok_or_else(|| Stop::Refused("no liberty library".into()))?;
        // Any library time unit: the limits are converted from user units at the boundary
        // (`user_time_to_sta` with the default library's scale), and repairClkNets repairs wire
        // length only. Witnessed: the reference gives a byte-identical tree on a library rescaled
        // to 1ps, and ours matches it.
        let limits = vyges_rsz::timing::Limits {
            design_max_transition: s.max_transition.map(|v| vyges_rsz::timing::user_time_to_sta(v, lib0.time_scale)),
            design_max_fanout: s.max_fanout.map(|v| v as f32),
            design_max_capacitance: s.max_capacitance.map(|v| vyges_rsz::timing::user_cap_to_sta(v, lib0.cap_scale)),
            port_max_capacitance: sdc_port_cap_limits(s, lib0.cap_scale),
            clock_slew_limits: Default::default(),
        };
        // A clock-scoped set_max_transition (`clockSlewLimit`, read by `repairNet`) is modelled
        // for repair_timing only, as the resizer's own repair_clock_nets refuses it.
        if s.max_transition_objects.iter().any(|d| d.objects.accessor == "get_clocks") {
            return vyges_cts::log::refuse("repair_clock_nets: set_max_transition on clocks is not modelled");
        }
        let masters = rsz_masters(&self.db)?;
        let mut dont_use = self.set_dont_use.clone();
        for lib in &self.libs {
            dont_use.extend(lib.cells.values().filter(|c| c.dont_use).map(|c| c.name.clone()));
        }
        // `setAllClocksPropagated` ran just before: every non-virtual clock is propagated.
        let clock_sources: Vec<String> = s.clocks.iter().filter(|c| !c.is_virtual()).flat_map(|c| c.sources.iter().cloned()).collect();
        let clocks: Vec<Vec<String>> = s.clocks.iter().map(|c| c.sources.clone()).collect();
        let netlist = vyges_grt::timer::netlist(&self.db);
        // The latency balancer's reading of the constraints, for its arrival table on the
        // repair's own graph (see `repair_clk_nets_then` below): `set_propagated_clock` taken out
        // (every real clock is), `[all_inputs]` / `[all_outputs]` delays as their ports (a clock
        // repair adds no port). `VYGES_CTS_FRESH_BALANCER`: the balancer times afresh.
        let balancer_sdc = (balancer_follows && std::env::var_os("VYGES_CTS_FRESH_BALANCER").is_none()).then(|| {
            let mut b = s.clone();
            b.propagated = Vec::new();
            vyges_rsz::env::expand_io_delay_ports(&mut b, &netlist);
            b
        });
        let time_scale = lib0.time_scale;
        let mut rc = self.rc.clone();
        rc.sort_clk_and_signal_layers();
        let caps = port_caps_at(None, Some(s), &libs, &netlist).map_err(refused)?;
        // `VYGES_RSZ_STAGES`: a `VYGSTAGE` line at each step of this setup (the top-down table)
        vyges_rsz::stage("rcn_setup_start");
        // 🔑 ONE logic simulation per constraint set and ONE clock-network walk for this design
        // state, shared by the estimate's skips, the constants-off-clock check and the resizer's
        // held skips — the reference's `Sim` and `ClkNetwork` are computed once and read by all
        // three (`ensureConstantsPropagated` / `ensureClkNetwork` are cached checks). Each of ours
        // ran its own: five simulations and three walks before the first repair.
        let timing = vyges_est::placement::Timing { liberty: Some(&self.liberty), clock_sources: clock_sources.clone(), propagated: true };
        // As the resizer's own repair_clock_nets: the SDC's constraint values (`set_case_analysis`,
        // `set_logic_*`) seed the simulation's constants, and none may reach a clock network.
        // The constraints are read here, their refusal reported where it always was (below); with
        // any constraint value, both simulations run on one read of the design.
        let constraints = sdc_constraints(s, &self.db);
        let (without, with) = match &constraints {
            Ok(c) if !(c.case.is_empty() && c.logic.is_empty()) => {
                let (a, b) = vyges_est::sim::constant_pins_without_and_with(&self.db, &self.liberty, c).map_err(|e| refused(format!("constant propagation: {e}")))?;
                (a, Some(b))
            }
            _ => (constant_values(&self.db, &self.liberty).map_err(refused)?, None),
        };
        vyges_rsz::stage("rcn_sim");
        let base_skips = vyges_est::placement::skips_with_constants(&self.db, &timing, &without).map_err(|e| refused(e.to_string()))?;
        vyges_rsz::stage("rcn_clock_walk");
        let parasitics = placement_parasitics_held_scenes(&self.db, &rc, &self.liberty, &clock_sources, true, 0.3, libs.scene_count(), &caps, Some(&base_skips)).map_err(refused)?;
        vyges_rsz::stage("rcn_estimate");
        let wire_rc: Vec<vyges_rsz::buffered_net::WireRc> = (0..libs.scene_count().max(1))
            .map(|k| {
                let v = rc.resolved(&self.tech, k);
                vyges_rsz::buffered_net::WireRc { h_res: v[0], v_res: v[1], h_cap: v[2], v_cap: v[3] }
            })
            .collect();
        let constraints = constraints.map_err(refused)?;
        // `constant_values_sdc`: the design's own constants when no constraint value is set
        let constant_values = with.unwrap_or_else(|| without.clone());
        constants_off_clock_networks_given(&self.db, base_skips.clock_nets(), &constraints, &constant_values, &without).map_err(refused)?;
        // read_sdc's deferred check is this one (the same constraints, this design state)
        self.constant_check = None;
        // the resizer's held skips (its `fresh_skips`: these constants, the same clock walk)
        let held_skips = base_skips.with_constants(&constant_values, &timing);
        drop(timing);
        vyges_rsz::stage("rcn_constants_check");
        let constants = constants_by_name(constant_values);
        let mut env = sdc_env(s, &libs, &netlist).map_err(refused)?;
        env.constants = constants.clone().into();
        let mpins = master_pins(&self.db).map_err(refused)?;
        let info = net_info(&self.db, &netlist).map_err(refused)?;
        let estimating = !no_signal_cap(&self.db, &rc);
        let core = self.core_area();
        let core = (core != (0, 0, 0, 0)).then_some(core);
        let port_caps = env.port_pin_cap.clone();
        let block_limits = sizing_limits(&self.db).map_err(refused)?;
        let dbu = self.db.tech_get_db_units_per_micron();
        // dbNetwork::id(pin): an instance terminal's odb id << 1, a port's << 1 | 1 (`PinSet`'s order).
        let ids: HashMap<String, u64> = {
            let mut m = HashMap::new();
            for v in &netlist.insts {
                for p in mpins.get(&v.1).into_iter().flatten() {
                    if let Ok(id) = self.db.iterm_id(&v.0, p) {
                        m.insert(format!("{}/{p}", v.0), u64::from(id) << 1);
                    }
                }
            }
            for b in self.db.block_get_b_terms() {
                if let Ok(id) = self.db.bterm_id(&b) {
                    m.insert(b, (u64::from(id) << 1) | 1);
                }
            }
            m
        };
        let liberty = self.liberty.clone();
        vyges_rsz::stage("rcn_env_names");
        let mut trace = vyges_rsz::trace::Trace::default();
        let mut rows: Option<Vec<(String, f32, String)>> = None;
        let (r, held) = {
            let mut design = RszDesign { constants, constraints, estimating, core, port_caps, propagated: true, sdc_pins: sdc_cap_pins(s), ..RszDesign::new(&mut self.db, &rc, &liberty, &libs, &clock_sources, netlist, parasitics, info) };
            if std::env::var_os("VYGES_CTS_FRESH_SKIPS").is_none() {
                design.hold_skips(held_skips).map_err(refused)?;
            }
            let inputs = vyges_rsz::repair_design::Inputs { libs: &libs, masters: &masters, dont_use: &dont_use, limits, clock_sources: &clock_sources, dbu, wire_rc, sdc: env, master_pins: mpins, sizing_limits: block_limits, clock_pattern: self.clock_pattern.clone() };
            let order = |p: &str| ids.get(p).copied().unwrap_or(u64::MAX);
            vyges_rsz::stage("rcn_design");
            // 🔑 The balancer's clock arrivals read off the repair's own first-scene graph, its
            // delays found incrementally after the last edit — not a new graph timed whole.
            // Reference rule (OpenROAD `LatencyBalancer::initSta`: `ensureGraph`,
            // `ensureClkNetwork`, `ensureClkArrivals` = `searchPreamble` (an incremental
            // `findDelays()`) + `findClkArrivals`, on the one `Sta` `repairClkNets` just edited).
            let mut after = |g: &vyges_sta::graph::Graph<'_>| -> Result<(), String> {
                if let Some(b) = &balancer_sdc {
                    rows = Some(clock_arrival_rows(g, b, &g.netlist, time_scale)?);
                }
                Ok(())
            };
            let after: Option<vyges_rsz::repair_design::AfterRepair<'_>> = if balancer_sdc.is_some() { Some(&mut after) } else { None };
            let r = vyges_rsz::repair_design::repair_clk_nets_then(&inputs, &mut design, clk_buffers, &clocks, &order, max_wire_length, &mut trace, after);
            vyges_rsz::stage("rcn_repair");
            // the session's timer as the repair leaves it: every net it left invalid estimated now
            // (`ensureWireParasitic` on each), as the next search would
            let held = match &r {
                Ok(_) if std::env::var_os("VYGES_CTS_FRESH_BALANCER").is_none() => {
                    use vyges_rsz::design::Design as _;
                    let invalid: Vec<String> = design.invalid.iter().cloned().collect();
                    let mut ok = true;
                    for n in &invalid {
                        ok &= design.ensure_wire_parasitic(n).is_ok();
                    }
                    vyges_rsz::stage("rcn_held_estimate");
                    ok.then(|| HeldTiming { parasitics: std::mem::take(&mut design.parasitics).into_scene(0), constants: design.constants.clone() })
                }
                _ => None,
            };
            (r, held)
        };
        if let Ok(path) = std::env::var("VYGES_CTS_RSZ_TRACE") {
            let _ = std::fs::write(&path, trace.text());
        }
        self.refresh();
        // the table read off the repair's graph, when it was (a failed repair reads none)
        self.clock_arrivals = match (&r, rows) {
            (Ok(_), Some(rows)) => Some(self.arrival_rows_table(rows)),
            _ => None,
        };
        self.held_timing = held;
        match r {
            Ok(outcome) => {
                for (code, msg) in outcome.clk_summary() {
                    let id = code.trim_start_matches("RSZ-").parse().unwrap_or(0);
                    log.info("RSZ", id, msg);
                }
                Ok(())
            }
            Err(vyges_rsz::Stop::Refused { msg, .. }) => vyges_cts::log::refuse(format!("repair_clock_nets: {msg}")),
            Err(vyges_rsz::Stop::Error { code, msg }) => match code.strip_prefix("RSZ-").and_then(|n| n.parse::<u32>().ok()) {
                Some(id) => log.error("RSZ", id, msg),
                None => vyges_cts::log::refuse(format!("repair_clock_nets: {code}: {msg}")),
            },
        }
    }
}

impl Design for CliDesign {
    fn core_size(&self) -> (i32, i32) {
        (self.db.block_get_core_area_dx(), self.db.block_get_core_area_dy())
    }
    fn dbu(&self) -> i32 {
        self.db.block_get_db_units_per_micron()
    }
    fn wire_signal_cap(&self) -> f64 {
        let v = self.rc.resolved(&self.tech, 0);
        if self.rc.resolve(&self.tech, |w| &w.signal_cap).is_empty() { 0.0 } else { (v[2] + v[3]) / 2.0 }
    }
    fn wire_clk_cap(&self) -> f64 {
        let v = self.rc.resolved(&self.tech, 0);
        if self.rc.resolve(&self.tech, |w| &w.clk_cap).is_empty() { 0.0 } else { (v[6] + v[7]) / 2.0 }
    }
    fn wire_clk_res(&self) -> f64 {
        let v = self.rc.resolved(&self.tech, 0);
        if self.rc.resolve(&self.tech, |w| &w.clk_res).is_empty() { 0.0 } else { (v[4] + v[5]) / 2.0 }
    }
    fn has_library(&self, name: &str) -> bool {
        self.libs.iter().any(|l| l.name == name)
    }
    fn find_net(&self, name: &str) -> Option<String> {
        self.net_ids().contains_key(name).then(|| name.to_string())
    }
    fn sdc_clocks(&self) -> Vec<SdcClock> {
        self.clocks.clone()
    }
    fn sdc_modes(&self) -> Vec<Vec<SdcClock>> {
        if self.modes.is_empty() {
            vec![self.clocks.clone()]
        } else {
            self.modes.iter().map(|(_, c)| c.clone()).collect()
        }
    }
    fn repair_clk_nets(&mut self, log: &mut Log, clk_buffers: &[String], max_wire_length: f64, balancer_follows: bool) -> Res<()> {
        let s = self.sdc.take().ok_or_else(|| Stop::Refused("repair_clock_nets without constraints: not modelled".into()))?;
        let r = self.repair_clk_nets_with(&s, log, clk_buffers, max_wire_length, balancer_follows);
        self.sdc = Some(s);
        // `VYGES_CTS_CHECK_HELD`: the table read off the repair's graph against the balancer's
        // own graph timed whole on the same state.
        if r.is_ok() && std::env::var_os("VYGES_CTS_CHECK_HELD").is_some() {
            if let Some(held) = self.clock_arrivals.take() {
                let fresh = self.clock_arrival_table().map_err(Stop::Refused)?;
                check_arrival_tables(&held, &fresh).map_err(Stop::Refused)?;
                self.clock_arrivals = Some(held);
            }
        }
        r
    }
    fn find_max_wire_length(&self) -> Res<f64> {
        let v = self.rc.resolved(&self.tech, 0);
        let rc = vyges_rsz::buffered_net::WireRc { h_res: v[0], v_res: v[1], h_cap: v[2], v_cap: v[3] };
        // No scene with a signal resistance: -inf, before any buffer is looked at.
        if self.rc.resolve(&self.tech, |w| &w.signal_res).is_empty() || (rc.h_res + rc.v_res) / 2.0 <= 0.0 {
            return Ok(f64::NEG_INFINITY);
        }
        let libs = self.rsz_libs();
        let masters = rsz_masters(&self.db)?;
        let mut dont_use = self.set_dont_use.clone();
        for lib in &self.libs {
            dont_use.extend(lib.cells.values().filter(|c| c.dont_use).map(|c| c.name.clone()));
        }
        // Clock buffers excluded: the resizer's default, which only its hold repair turns off.
        let buffers = vyges_rsz::preamble::find_buffers_with(&libs, &masters, &dont_use, true, &self.clock_pattern).map_err(|e| Stop::Refused(format!("findBuffers: {}", e.message())))?;
        let (tgt_slews, _, _) = vyges_rsz::preamble::find_target_loads(&libs, &buffers.cells, &dont_use);
        let mut master_pins = HashMap::new();
        for m in &self.masters {
            let terms = self.db.master_mterms(m).map_err(|e| Stop::Refused(format!("{m}: {e}")))?;
            master_pins.insert(m.clone(), terms.into_iter().filter(|(_, t)| t != "POWER" && t != "GROUND").map(|(n, _)| n).collect());
        }
        // One wire RC per scene: `-corner` is refused with scenes, so every scene has the same.
        let wire_rc = vec![rc; libs.scene_count()];
        let ctx = vyges_rsz::max_wire_length::Ctx { libs: &libs, buffers: &buffers.cells, tgt_slews, wire_rc: &wire_rc, master_pins: &master_pins };
        let mut lengths = Vec::new();
        vyges_rsz::max_wire_length::find_max_wire_length(&ctx, &mut lengths).map_err(|e| Stop::Refused(format!("findMaxWireLength: {}", e.message())))
    }
    fn iterm_shape_boxes(&self, inst: &str, pin: &str) -> Vec<(i32, i32, i32, i32)> {
        self.db.iterm_shape_boxes(inst, pin)
    }
    fn core_area(&self) -> (i32, i32, i32, i32) {
        (self.db.block_get_core_area_x_min(), self.db.block_get_core_area_y_min(), self.db.block_get_core_area_x_max(), self.db.block_get_core_area_y_max())
    }
    fn master_size(&self, name: &str) -> Option<(i32, i32)> {
        self.masters.contains(name).then(|| (self.db.master_get_width(name) as i32, self.db.master_get_height(name) as i32))
    }
    fn merge_blockages(&self, bloat_w: i32, bloat_h: i32) -> (u32, u32, Vec<vyges_cts::run::Rect>) {
        self.db.cts_merge_blockages(bloat_w, bloat_h)
    }
    fn buffer_fanout_limit(&self, buffer: &str) -> Res<i32> {
        if self.sdc_max_fanout {
            return vyges_cts::log::refuse("set_max_fanout on a port or pin (the SDC fanout limits) is not modelled");
        }
        let mut fanout = i32::MAX;
        // The design's own limit first, the tightest across the modes; without an output port it
        // is the only one read.
        if let Some(f) = tightest_across_modes(self.active_fanout_limits().map(|l| l.design)) {
            fanout = fanout.min(f);
        }
        // The first output terminal that is not a supply.
        let out = self.db.master_get_m_terms(buffer).into_iter().find(|t| {
            let sig = self.db.mterm_get_sig_type(buffer, t);
            sig != "POWER" && sig != "GROUND" && self.db.mterm_get_io_type(buffer, t) == "OUTPUT"
        });
        // Without an output port only the design's limit is read.
        let Some(out) = out else { return Ok(if fanout == i32::MAX { 0 } else { fanout }) };
        if let Some(f) = tightest_across_modes(self.active_fanout_limits().map(|l| l.cells.get(buffer).copied())) {
            fanout = fanout.min(f);
        }
        let Some((lib, cell)) = self.libs.iter().find_map(|l| l.cells.get(buffer).map(|c| (l, c))) else {
            return vyges_cts::log::refuse(format!("{buffer}: no liberty cell"));
        };
        let Some(port) = cell.ports.iter().find(|p| p.name == out) else {
            return vyges_cts::log::refuse(format!("{buffer}/{out}: no liberty port"));
        };
        if let Some(f) = port.max_fanout {
            fanout = fanout.min(f as i32);
        } else if let Some(f) = lib.default_max_fanout {
            fanout = fanout.min(f as i32);
        }
        Ok(if fanout == i32::MAX { 0 } else { fanout })
    }
}

impl CliDesign {
    /// The command mode's limits (`cmdMode()->sdc()`), which `read_sdc` and `set_max_fanout` set.
    fn fanout_limits_mut(&mut self) -> &mut FanoutLimits {
        match self.cur_mode {
            Some(i) => &mut self.mode_fanout[i],
            None => &mut self.default_fanout,
        }
    }

    /// The modes `openSta_->modes()` holds: the default one until a mode is made, then the made
    /// ones (as `sdc_modes` reads them).
    fn active_fanout_limits(&self) -> impl Iterator<Item = &FanoutLimits> {
        let all: Vec<&FanoutLimits> = if self.mode_fanout.is_empty() { vec![&self.default_fanout] } else { self.mode_fanout.iter().collect() };
        all.into_iter()
    }
}

/// A liberty file's text. The reference opens every liberty through `gzstream::igzstream`
/// (`parseLibertyFile`), i.e. zlib's `gzopen`, which reads a gzip stream or plain text alike and
/// tells them apart by CONTENT, not by the file's name.
fn read_liberty_text(path: &str) -> Result<String, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    liberty_text(bytes).map_err(|e| format!("{path}: {e}"))
}

/// `gzopen`'s rule: a stream that starts with the gzip magic (1f 8b) is decompressed, every
/// member in turn as `gzread` does; anything else is read as it is.
fn liberty_text(bytes: Vec<u8>) -> Result<String, String> {
    if bytes.starts_with(&[0x1f, 0x8b]) {
        use std::io::Read;
        let mut s = String::new();
        flate2::read::MultiGzDecoder::new(bytes.as_slice()).read_to_string(&mut s).map_err(|e| e.to_string())?;
        Ok(s)
    } else {
        String::from_utf8(bytes).map_err(|e| e.to_string())
    }
}

fn run(job: &Value) -> Result<Value, String> {
    let mut d = CliDesign::empty();
    let mut o = Options::default();
    let mut log = Log::with_events("vyges-cts");
    let mut pre: Vec<String> = Vec::new();
    let units = |l: &vyges_est::liberty::LibertyClocks| -> Result<vyges_est::rc::Units, String> {
        let u = l.units.ok_or("RC before a liberty library: the timer's default units are not modelled")?;
        Ok(vyges_est::rc::Units { resistance: u.resistance, capacitance: u.capacitance, distance: u.distance })
    };
    let finish = |log: Log, pre: &[String], status: &str, reason: Option<String>| json!({"tool": "vyges-cts", "status": status, "reason": reason, "before": pre, "lines": log.lines(), "trace": log.trace});
    for step in job["steps"].as_array().ok_or("steps")? {
        let cmd = step["cmd"].as_str().ok_or("cmd")?;
        let args: Vec<String> = step["args"].as_array().map(|a| a.iter().filter_map(Value::as_str).map(String::from).collect()).unwrap_or_default();
        let r: Res<Option<Outcome>> = (|| {
            match cmd {
                "read_db" => {
                    let path = args.last().ok_or_else(|| Stop::Refused("read_db path".into()))?;
                    d.db = Db::open(path).map_err(|e| Stop::Refused(format!("{path}: {e}")))?;
                    d.tech = d.db.tech_get_name();
                    d.refresh();
                }
                "read_liberty" => {
                    if args.iter().any(|a| a.starts_with('-')) {
                        return vyges_cts::log::refuse(format!("read_liberty {}: options are not modelled", args.join(" ")));
                    }
                    let path = args.last().ok_or_else(|| Stop::Refused("read_liberty path".into()))?;
                    let text = read_liberty_text(path).map_err(Stop::Refused)?;
                    d.liberty.read(&text).map_err(|e| Stop::Refused(format!("{path}: {e}")))?;
                    let group = vyges_sta::liberty_parse::parse(&text).map_err(|e| Stop::Refused(format!("{path}: {e}")))?;
                    d.equiv = std::cell::OnceCell::new();
                    d.libs.push(Library::read(&group).map_err(|e| Stop::Refused(format!("{path}: {e} (not modelled)")))?);
                    d.lib_paths.push(path.clone());
                }
                // Not a command at the pin (OpenSTA 3.0 scenes): `define_scene` is.
                "define_corners" => return vyges_cts::log::refuse("define_corners: not a command at the pin (define_scene is)"),
                "define_scene" => d.define_scene(&args)?,
                "set_scene" => {
                    let [name] = args.as_slice() else { return vyges_cts::log::refuse("set_scene: needs one scene name") };
                    let Some(i) = d.scenes.iter().position(|(n, _)| n == name) else { return vyges_cts::log::refuse(format!("set_scene {name}: no such scene")) };
                    d.cmd_scene = Some(i);
                    d.scene_cmds.push((String::new(), vec![name.clone()]));

                }
                "set_wire_rc" | "set_layer_rc" if !d.scenes.is_empty() && args.iter().any(|a| a == "-corner") => {
                    return vyges_cts::log::refuse(format!("{cmd} -corner with scenes defined (the command scene's wire RC): not modelled"));
                }
                "set_wire_rc" => {
                    d.rc.check_set_wire_rc(&d.db, &args).map_err(Stop::Refused)?;
                    d.rc.set_wire_rc(&d.db, units(&d.liberty).map_err(Stop::Refused)?, &args).map_err(Stop::Refused)?;
                }
                "set_layer_rc" => d.rc.set_layer_rc(&mut d.db, units(&d.liberty).map_err(Stop::Refused)?, &args).map_err(Stop::Refused)?,
                "set_dont_use" => {
                    for a in &args {
                        for pat in a.split_whitespace() {
                            if pat.contains(['/', '[', ']', '\\']) || (pat.starts_with('_') && pat.contains("_p_")) {
                                return vyges_cts::log::refuse(format!("set_dont_use {pat}: not a plain cell pattern (not modelled)"));
                            }
                            for lib in &d.libs {
                                let hits: Vec<String> = lib.cells.keys().filter(|c| glob_match(pat, c)).cloned().collect();
                                d.dont_use.extend(hits.iter().cloned());
                                d.set_dont_use.extend(hits);
                            }
                        }
                    }
                }
                "set_debug_level" => {
                    let [tool, group, level] = args.as_slice() else { return vyges_cts::log::refuse("set_debug_level: needs a tool, a group and a level") };
                    let level: i32 = level.parse().map_err(|_| Stop::Refused(format!("set_debug_level {level}: not an integer")))?;
                    log.set_debug_level(tool, group, level);
                }
                "read_sdc" => {
                    let path = args.last().ok_or_else(|| Stop::Refused("read_sdc path".into()))?;
                    // The constraints this read replaces are checked now, on the design they were
                    // read against (nothing later reads them).
                    d.check_constants_off_clock()?;
                    // Read against the linked design, as the reference does: object queries select
                    // from the database's ports, instances and pins.
                    let s = if d.db.inst_names().is_empty() {
                        vyges_loom::sdc::Sdc::load(path)
                    } else {
                        let libs = d.rsz_libs();
                        vyges_loom::sdc::Sdc::load_with(path, &vyges_rsz::env::sdc_design(&d.db, &libs))
                    }
                    .map_err(|e| Stop::Refused(format!("{path}: {}", e.0)))?;
                    if let Some(q) = s.unevaluated_queries.first() {
                        return vyges_cts::log::refuse(format!("{path}: {q}: object query not evaluated, not modelled"));
                    }
                    for c in ["set_disable_timing", "create_generated_clock"] {
                        if s.ignored.iter().any(|i| i == c) {
                            return vyges_cts::log::refuse(format!("{path}: {c} (the clock network it changes) is not modelled"));
                        }
                    }
                    // `set_case_analysis` / `set_logic_*`: the mode's simulation constants. TritonCTS
                    // reads no constant itself: clock nets come from `findClkNets` (`ClkTreeSearchPred`
                    // tests disabled constraints, never a constant) and its own pin walks; the latency
                    // balancer's arrivals do see them (the search skips constant vertices), so the
                    // arrival table takes them. A constant landing on a clock net is refused (the
                    // resizer's rule for its own clock-pin walks) — checked when first needed, not
                    // here (`check_constants_off_clock`).
                    d.constant_check = (!s.case_values.is_empty() || !s.logic_values.is_empty()).then(|| path.clone());
                    // `set_max_fanout V [current_design]` is the design's limit (read); on any other
                    // object it is not modelled.
                    d.sdc_max_fanout = s.max_fanout_on_objects;
                    d.fanout_limits_mut().design = s.max_fanout.map(|v| v as f32);
                    d.clocks = s
                        .clocks
                        .iter()
                        .map(|c| SdcClock {
                            name: c.name.clone(),
                            leaf_pins: c.sources.iter().filter(|x| !x.is_empty()).map(|x| if d.bterms.contains(x) { Pin::Port(x.clone()) } else { Pin::Term(split_iterm(x)) }).collect(),
                        })
                        .collect();
                    if let Some(i) = d.cur_mode {
                        d.modes[i].1 = d.clocks.clone();
                    }
                    d.sdc = Some(s);
                }
                // `set_mode name`: later SDC is that mode's; a new name makes a mode, appended
                // (the timer keeps modes in creation order and drops the default mode).
                "set_mode" => {
                    let [name] = args.as_slice() else { return vyges_cts::log::refuse("set_mode: needs one mode name") };
                    let i = match d.modes.iter().position(|(n, _)| n == name) {
                        Some(i) => i,
                        None => {
                            d.modes.push((name.clone(), Vec::new()));
                            d.mode_fanout.push(FanoutLimits::default());
                            d.modes.len() - 1
                        }
                    };
                    d.cur_mode = Some(i);
                }
                "set_routing_alpha" => d.routing_alpha_set = true,
                "set_max_fanout" => {
                    // `set_max_fanout value objects`: only library cells (by name) are modelled.
                    let [value, objects] = args.as_slice() else { return vyges_cts::log::refuse(format!("set_max_fanout {}: not a value and objects", args.join(" "))) };
                    let v: f32 = value.parse().map_err(|_| Stop::Refused(format!("set_max_fanout {value}: not a number")))?;
                    for name in objects.split_whitespace() {
                        if d.libs.iter().any(|l| l.cells.contains_key(name)) {
                            d.fanout_limits_mut().cells.insert(name.to_string(), v);
                        } else {
                            return vyges_cts::log::refuse(format!("set_max_fanout on {name} (not a library cell) is not modelled"));
                        }
                    }
                }
                "set_cts_config" => {
                    let dd = &d;
                    vyges_cts::options::set_cts_config(&mut o, &mut log, &MastersOf(dd), &args, &mut |o, log, b| vyges_cts::buffers::set_buffer_list(o, log, dd, b))?;
                    // The resizer's clock-buffer pattern, as set_cts_config left it.
                    d.clock_pattern = vyges_rsz::preamble::ClockPattern::from_settings(o.clock_buffer_string.as_deref(), o.clock_buffer_footprint.as_deref());
                }
                "clock_tree_synthesis" => {
                    d.scenes_modelled()?;
                    // The command's own lines only: what the steps before it printed is kept apart.
                    pre.extend(log.take_lines());
                    return vyges_cts::run::clock_tree_synthesis(&mut o, &mut log, &mut d, &args).map(Some);
                }
                other => return vyges_cts::log::refuse(format!("{other}: not a modelled step")),
            }
            Ok(None)
        })();
        // read_sdc's deferred constant-on-clock check, when nothing in the command ran it: before
        // any result is reported or written
        let r = match r {
            Ok(None) | Err(Stop::Refused(_)) => r,
            _ => d.check_constants_off_clock().and(r),
        };
        match r {
            Ok(None) => {}
            // No clock net: the command's whole output, nothing to build — checked (clock_nets 0).
            Ok(Some(Outcome::NoClockNets)) => {
                let mut v = finish(log, &pre, "up_to_date", None);
                v["clock_nets"] = json!(0);
                return Ok(v);
            }
            // Clock nets found and the trees built in memory: what is modelled ends here
            // (`modelled_through`); nothing is written, so the command is refused rather than done.
            // The trees written: the command is done; the design is written when the job asks.
            Ok(Some(Outcome::Done(f))) => {
                if let Some(path) = job["write_def"].as_str() {
                    d.db.write_def(path).map_err(|e| format!("write_def {path}: {e}"))?;
                }
                if let Some(path) = job["write_db"].as_str() {
                    d.db.write(path).map_err(|e| format!("write_db {path}: {e}"))?;
                }
                let mut v = finish(log, &pre, "done", None);
                v["clock_nets"] = json!(f.builders.len());
                return Ok(v);
            }
            Ok(Some(Outcome::Built(f, _))) => {
                let mut v = finish(log, &pre, "refused", Some("writing the clock trees to the database is not modelled yet".into()));
                v["modelled_through"] = json!("htree");
                v["clock_nets"] = json!(f.builders.len());
                v["builders"] = json!(f.builders.iter().map(|b| json!({"net": b.net, "input_net": b.input_net, "clock": b.sdc_clock, "sinks": b.sinks.len(), "parent": b.parent, "tree_type": b.tree_type})).collect::<Vec<_>>());
                return Ok(v);
            }
            Err(Stop::Error { tool, id }) => {
                let mut v = finish(log, &pre, "error", Some(format!("{tool}-{id:04}")));
                v["code"] = json!(format!("{tool}-{id:04}"));
                return Ok(v);
            }
            Err(Stop::Refused(why)) => return Ok(finish(log, &pre, "refused", Some(why))),
        }
    }
    if let Err(Stop::Refused(why)) = d.check_constants_off_clock() {
        return Ok(finish(log, &pre, "refused", Some(why)));
    }
    // No clock_tree_synthesis step: nothing was checked.
    Ok(finish(log, &pre, "vacuous", Some("the job has no clock_tree_synthesis step".into())))
}

struct MastersOf<'a>(&'a CliDesign);

impl vyges_cts::options::Masters for MastersOf<'_> {
    fn has_master(&self, name: &str) -> bool {
        self.0.masters.contains(name)
    }
}

const USAGE: &str = "\
vyges physical cts — clock tree synthesis of a placed design: the clock buffers chosen, each clock
net found and its sinks collected (the trees themselves are not built yet)

USAGE:
  vyges physical cts clock_tree_synthesis <job.json> [-o FILE]
  vyges physical cts --describe
  vyges physical cts --help
  vyges physical cts --version

JOB FIELDS:
  steps        required — the commands in order, each {\"cmd\": ..., \"args\": [...]}, as a flow
               script passes them: read_db, read_liberty, set_wire_rc, set_layer_rc,
               set_dont_use, set_debug_level, set_mode, read_sdc, set_cts_config, set_max_fanout,
               then clock_tree_synthesis [options]
  write_def    optional — where to write the design as DEF when the command is done
  write_db     optional — where to write the design as a database when the command is done

MODELLED:
  the buffer list (given, or inferred from the libraries), the root, sink and characterization
  buffers, clock-gate cloning, every clock net and its sinks, the characterization, each net's
  H-tree (sink clustering, simple segments, the obstruction-aware legalizer, macro and register
  trees), the trees written with their dummy loads and clock NDRs, the per-tree report, and the
  latency balancing of trees with sub-trees — the report's lines are the command's own, in its
  order.
  Not yet: -repair_clock_nets, hierarchical designs, clock buffer strings and footprints.

OPTIONS:
  -o FILE               write the JSON report to FILE instead of stdout
  --json                accepted; the report is JSON either way
  --describe            print a machine-readable JSON description of the command
  --bug-report          file a bug (central: vyges/community)
  --feature-request     request a feature (central)
  --sponsor             sponsor Vyges (github.com/sponsors/vyges-ip)
  --star                star this tool on GitHub

EXIT STATUS:
  0  done         the clock trees were built, written to the design and reported
  0  up_to_date   clock nets were looked for and none was found: nothing to build
  2  vacuous      the job has no clock_tree_synthesis step. NOT a pass.
  2  error        usage, unreadable input, or an error the command raises (its line is reported)
  3  refused      an input or a stage this engine does not model — see `reason` (and
                  `modelled_through` when the trees were built but not written)
";

const PIN_TOKEN: &str = "@OPENROAD_PIN@";

fn describe() -> String {
    DESCRIBE.replace(PIN_TOKEN, vyges_opendb::OPENROAD_PIN)
}

const DESCRIBE: &str = r#"{
  "schema": "vyges-tool-descriptor/1.1",
  "openroad_pin": "@OPENROAD_PIN@",
  "name": "cts",
  "summary": "clock tree synthesis of a placed design: clock buffers chosen, clock nets found, an H-tree built per net and written with its dummy loads",
  "maturity": "structured",
  "provenance_limitations": [
    "input_hash covers the argument vector, not the content of the job file or of the design files it names.",
    "status is one of done, up_to_date, vacuous, refused or error. done means the trees were built, written and reported; up_to_date means clock nets were looked for and none was found. A run that needs a stage not yet modelled (sink clustering, clock NDRs, clock-net repair, latency balancing of sub-trees) is refused, with modelled_through: htree when the trees were built but not written. The declared assertion passes on done and up_to_date. Exit status is 0 for done and up_to_date, 2 for vacuous and for error, 3 for refused.",
    "Modelled: buffer list inference, root/sink/characterization buffer selection, clock-gate cloning, clock-net discovery through gaters and bidirect pads. Refused rather than guessed: hierarchical designs where a clone or register-tree buffer is made, insertion-delay (clock-tree-path) cells, several scenes whose first scene is not the link library, set_disable_timing, a case-analysis constant on a clock net and generated clocks."
  ],
  "invocation": {
    "args_template": ["clock_tree_synthesis", "{job}"],
    "optional": [ { "arg": "out", "flag": "-o" } ],
    "emits_json": true
  },
  "inputs": {
    "type": "object",
    "required": ["job"],
    "properties": {
      "job": { "type": ["string", "object"], "description": "the JSON job {steps: [{cmd, args}]}: a path to the file, or the job object itself (the server writes it to a content-addressed file)" },
      "out": { "type": "string", "description": "write the JSON report to FILE instead of stdout" }
    }
  },
  "consumes": ["job"],
  "artifacts": [],
  "assertion": {
    "id": "clock-trees-built",
    "field": "status",
    "pass_when": { "in": ["done", "up_to_date"] }
  }
}"#;

fn link(flag: &str) -> Option<(&'static str, &'static str)> {
    Some(match flag {
        "--bug-report" => ("Report a bug", "https://github.com/vyges/community/issues/new?template=bug_report_template.yaml"),
        "--feature-request" => ("Request a feature", "https://github.com/vyges/community/issues/new?labels=enhancement"),
        "--sponsor" => ("Sponsor Vyges", "https://github.com/sponsors/vyges-ip"),
        "--star" => ("Star this tool", "https://github.com/vyges-tools/cts"),
        _ => return None,
    })
}

fn exit_for(status: &str) -> u8 {
    match status {
        "done" | "up_to_date" => 0,
        "refused" => 3,
        _ => 2,
    }
}

// On Linux the whole binary (Rust, C and C++) allocates through TCMalloc, as the reference does: naming
// the crate links it in place of `malloc` and `operator new`. See Cargo.toml for the pin.
// Not when this file is built into the library as `cli_main` (feature `suite`): the suite's binaries link
// it themselves.
#[cfg(not(feature = "suite"))]
extern crate vyges_tcmalloc_lib;

pub fn main() -> std::process::ExitCode {
    use std::process::ExitCode;
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut out: Option<String> = None;
    let mut positional: Vec<&str> = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-o" => match args.get(i + 1) {
                Some(v) => {
                    out = Some(v.clone());
                    i += 1;
                }
                None => {
                    eprintln!("vyges-cts: -o needs a FILE");
                    return ExitCode::from(2);
                }
            },
            "--json" => {}
            a if a.starts_with('-') && !positional.is_empty() => {
                eprintln!("vyges-cts: unknown option {a}\n\n{USAGE}");
                return ExitCode::from(2);
            }
            a => positional.push(a),
        }
        i += 1;
    }
    match positional.first().copied() {
        None | Some("-h") | Some("--help") => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Some("-V") | Some("--version") => {
            println!("vyges-cts {} ({})\nCopyright (c) Vyges. Apache-2.0.", env!("CARGO_PKG_VERSION"), env!("VYGES_GIT_SHA"));
            return ExitCode::SUCCESS;
        }
        Some("--describe") => {
            println!("{}", describe());
            return ExitCode::SUCCESS;
        }
        Some(f) if link(f).is_some() => {
            let (label, url) = link(f).expect("a link flag");
            println!("{label}:\n  {url}");
            return ExitCode::SUCCESS;
        }
        Some("clock_tree_synthesis") if positional.len() == 2 => {}
        _ => {
            eprint!("{USAGE}");
            return ExitCode::from(2);
        }
    }
    let path = positional[1];
    let report = match std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}")).and_then(|t| serde_json::from_str::<Value>(&t).map_err(|e| format!("{path}: {e}"))) {
        Err(e) => json!({ "tool": "vyges-cts", "status": "error", "reason": e }),
        Ok(job) => match run(&job) {
            Ok(r) => r,
            Err(e) => json!({ "tool": "vyges-cts", "status": "error", "reason": e }),
        },
    };
    let status = report["status"].as_str().unwrap_or("error").to_string();
    emit_refusal(&report);
    let text = format!("{report}\n");
    match &out {
        Some(f) => {
            if let Err(e) = std::fs::write(f, &text) {
                eprintln!("vyges-cts: {f}: {e}");
                return ExitCode::from(2);
            }
        }
        None => print!("{text}"),
    }
    ExitCode::from(exit_for(&status))
}

/// A refusal as an event (`vyges-events/1.0`) under `CTS-REFUSED`; the run's lines were emitted
/// as they printed. The JSON report is unchanged.
fn emit_refusal(report: &Value) {
    use vyges_events::{emit, Event, Severity};
    if report["status"] == "refused" {
        if let Some(why) = report["reason"].as_str() {
            emit(&Event::new("vyges-cts", Severity::Warn, why.to_string()).with_code("CTS-REFUSED"));
        }
    }
}

#[cfg(test)]
mod tests {
    /// Upstream rule (`getBufferFanoutLimit`, 1202091e44 at the pin): every mode's limit is read
    /// and the tightest wins; a mode stating none does not loosen it; none at all is no limit.
    #[test]
    fn the_fanout_limit_is_the_tightest_across_the_modes() {
        assert_eq!(super::tightest_across_modes([Some(20.0), Some(12.0), None].into_iter()), Some(12));
        assert_eq!(super::tightest_across_modes([None, Some(30.0)].into_iter()), Some(30));
        assert_eq!(super::tightest_across_modes([None, None].into_iter()), None);
    }

    use super::*;

    #[test]
    fn the_descriptor_is_valid_json_and_names_the_engine() {
        let d: Value = serde_json::from_str(&describe()).expect("--describe must be valid JSON");
        assert_eq!(d["name"], "cts");
        assert_eq!(d["openroad_pin"].as_str().map(str::len), Some(40));
    }

    // ⛔ `maturity` has exactly THREE legal values — discovered, structured, workflow-validated —
    // and the parser maps anything else to `discovered`, where the verdict is suppressed to
    // `unknown`. This engine said `experimental`, which threw every verdict away. `structured`:
    // a versioned operation, a normalized result and a declared assertion; the correlation
    // harness lives outside the repository, so not `workflow-validated`.
    #[test]
    fn the_maturity_is_a_legal_rung() {
        let d: Value = serde_json::from_str(&describe()).expect("--describe must be valid JSON");
        let m = d["maturity"].as_str().expect("maturity is a string");
        assert!(["discovered", "structured", "workflow-validated"].contains(&m), "{m}");
        assert_eq!(m, "structured");
    }

    /// `parseLibertyFile` reads through `gzstream::igzstream` (zlib `gzopen`): gzip or plain is
    /// decided by the stream's first bytes, never by the name, and every gzip member is read.
    #[test]
    fn a_liberty_is_gunzipped_by_its_content_not_its_name() {
        use flate2::{write::GzEncoder, Compression};
        use std::io::Write;
        let gz = |t: &str| {
            let mut e = GzEncoder::new(Vec::new(), Compression::default());
            e.write_all(t.as_bytes()).expect("writing to a Vec cannot fail");
            e.finish().expect("finishing a Vec cannot fail")
        };
        assert_eq!(liberty_text(b"library (x) { }".to_vec()).unwrap(), "library (x) { }");
        assert_eq!(liberty_text(gz("library (y) { }")).unwrap(), "library (y) { }");
        let mut two = gz("library (z) ");
        two.extend(gz("{ }"));
        assert_eq!(liberty_text(two).unwrap(), "library (z) { }", "every member, as gzread reads them");
        // Named `.lib` but gzipped (and the reverse) on disk: the content decides.
        let dir = std::env::temp_dir().join(format!("vyges-cts-gz-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (a, b) = (dir.join("a.lib"), dir.join("b.lib.gz"));
        std::fs::write(&a, gz("library (a) { }")).unwrap();
        std::fs::write(&b, "library (b) { }").unwrap();
        assert_eq!(read_liberty_text(a.to_str().unwrap()).unwrap(), "library (a) { }");
        assert_eq!(read_liberty_text(b.to_str().unwrap()).unwrap(), "library (b) { }");
        assert!(liberty_text(vec![0x1f, 0x8b, 0, 0]).is_err(), "a broken gzip stream is an error");
    }

    /// Upstream rule (TechChar, LatencyBalancer, `LibertyCell::timingArcSets` keyed by the link
    /// cell's ports; witnessed on insertion_delay / inverters / post_cts_opt with Nangate45
    /// slow/typ/fast scenes): clock_tree_synthesis runs on the FIRST scene's cells for timing
    /// and characterisation and on the link cells (first library read) for everything else; the
    /// command scene does not move it. Reading typ first but defining the slow scene first gives
    /// a third tree, neither library's: that split is refused, not guessed.
    #[test]
    fn the_trees_are_the_first_scenes_and_a_split_from_the_link_library_is_refused() {
        let lib = |name: &str, cells: &[&str]| {
            let body: String = cells.iter().map(|c| format!("cell ({c}) {{ area : 1 ; }}\n")).collect();
            Library::read(&vyges_sta::liberty_parse::parse(&format!("library ({name}) {{\n time_unit : \"1ns\" ;\n{body}}}\n")).unwrap()).unwrap()
        };
        let design = |order: &[(&str, &str)]| {
            let mut d = CliDesign::empty();
            for (path, name) in order {
                d.libs.push(lib(name, if *name == "macro" { &["M"] } else { &["BUF", "INV"] }));
                d.lib_paths.push(path.to_string());
            }
            d
        };
        let words = |s: &str| s.split(' ').map(str::to_string).collect::<Vec<_>>();
        let scene = |d: &mut CliDesign, name: &str, libs: &str| d.define_scene(&[name.to_string(), "-liberty".into(), libs.to_string()]);
        // read slow, typ, macro; scenes ss, tt: the first scene is the link library
        let mut d = design(&[("s.lib", "slow"), ("t.lib", "typ"), ("m.lib", "macro")]);
        scene(&mut d, "ss", "s.lib m.lib").unwrap();
        scene(&mut d, "tt", "typ macro").unwrap();
        assert_eq!(d.scenes, vec![("ss".to_string(), vec![0, 2]), ("tt".to_string(), vec![1, 2])]);
        assert!(d.scenes_modelled().is_ok());
        d.define_scene(&words("ff -liberty f.lib")).expect_err("a library never read");
        // typ read first, slow scene defined first: refused
        let mut d = design(&[("t.lib", "typ"), ("s.lib", "slow"), ("m.lib", "macro")]);
        scene(&mut d, "ss", "s.lib m.lib").unwrap();
        scene(&mut d, "tt", "t.lib m.lib").unwrap();
        assert!(d.scenes_modelled().is_err());
        // the same reads, the typ scene first (whatever the command scene): modelled
        let mut d = design(&[("t.lib", "typ"), ("s.lib", "slow"), ("m.lib", "macro")]);
        scene(&mut d, "tt", "t.lib m.lib").unwrap();
        scene(&mut d, "ss", "s.lib m.lib").unwrap();
        d.cmd_scene = Some(1);
        assert!(d.scenes_modelled().is_ok());
        // one library in every scene (several modes): modelled
        let mut d = design(&[("t.lib", "typ")]);
        for m in ["func", "test"] {
            d.define_scene(&words(&format!("scene_{m} -mode {m} -liberty typ"))).unwrap();
        }
        assert!(d.scenes_modelled().is_ok());
    }

    // Rule (vacuous convention): only a checked nothing-to-do exits 0; a refusal never does.
    /// Reference rule (OpenSTA): `read_sdc`'s `set_case_analysis` / `set_logic_*` only record the
    /// value and the simulation runs when a search first needs it, once per netlist state. Ours
    /// defers the constant-on-clock check the same way: `read_sdc` leaves it pending, the first
    /// consumer runs it once and a second ask runs nothing.
    #[test]
    fn the_constant_on_clock_check_is_deferred_and_runs_once() {
        let mut d = CliDesign::empty();
        d.sdc = Some(vyges_loom::sdc::Sdc::default());
        assert!(d.check_constants_off_clock().is_ok(), "nothing pending: nothing checked");
        d.constant_check = Some("c.sdc".into());
        assert!(d.check_constants_off_clock().is_ok(), "no clock source: no clock net to reach");
        assert_eq!(d.constant_check, None, "the check is taken by its first consumer");
        // a pending check without constraints (nothing read since) is dropped, not an error
        d.sdc = None;
        d.constant_check = Some("c.sdc".into());
        assert!(d.check_constants_off_clock().is_ok());
        assert_eq!(d.constant_check, None);
    }

    /// Rule (OpenDB `dbNet::getId`: a net's id as the block holds it when asked; the CTS reference
    /// asks after each edit): the id map read when first asked after a refresh is the one the
    /// refresh would have read, and a net created or destroyed before that first ask is taken in
    /// the order the database saw it, as with a map read at the refresh.
    #[test]
    fn the_net_ids_read_late_are_the_ones_a_refresh_read() {
        let dir = std::env::temp_dir().join(format!("cts-net-ids-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let lef = "VERSION 5.8 ;\nUNITS\n  DATABASE MICRONS 1000 ;\nEND UNITS\nLAYER M1\n  TYPE ROUTING ;\n  DIRECTION HORIZONTAL ;\n  PITCH 0.2 ;\n  WIDTH 0.1 ;\nEND M1\nEND LIBRARY\n";
        let def = "VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 10000 10000 ) ;\nNETS 3 ;\n- a ;\n- b ;\n- c ;\nEND NETS\nEND DESIGN\n";
        std::fs::write(dir.join("t.lef"), lef).unwrap();
        std::fs::write(dir.join("t.def"), def).unwrap();
        let mut d = CliDesign::empty();
        d.db.read_lef(dir.join("t.lef")).unwrap();
        d.db.read_def(dir.join("t.def"), "full").unwrap();
        d.refresh();
        let at_refresh = net_ids_of(d.db.block_get_nets());
        assert_eq!(at_refresh.len(), 3, "the three nets read");
        assert_eq!(d.net_ids(), &at_refresh, "read late: the map the refresh would have read");
        // an edit with a refresh (as each delay buffer): the next ask reads the edited block
        d.db.create_net("d").unwrap();
        d.refresh();
        assert_eq!(d.net_ids(), &net_ids_of(d.db.block_get_nets()));
        assert_eq!(d.net_id("d"), 3);
        // an edit WITHOUT a refresh, before the first ask: as on a map read at the refresh
        d.refresh();
        let before = net_ids_of(d.db.block_get_nets());
        vyges_cts::write::TreeDb::destroy_net(&mut d, "b").unwrap();
        let mut want = before.clone();
        want.remove("b");
        assert_eq!(d.net_ids(), &want, "the destroyed net gone, every other id as at the refresh");
        vyges_cts::write::TreeDb::create_clock_net(&mut d, "e").unwrap();
        want.insert("e".into(), want.len() as u32);
        assert_eq!(d.net_ids(), &want);
        assert!(vyges_cts::write::TreeDb::create_clock_net(&mut d, "e").is_err(), "a second e is refused");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn only_done_and_up_to_date_exit_zero() {
        assert_eq!(exit_for("done"), 0);
        assert_eq!(exit_for("up_to_date"), 0);
        assert_eq!(exit_for("refused"), 3);
        assert_eq!(exit_for("vacuous"), 2);
        assert_eq!(exit_for("error"), 2);
    }
}

#[cfg(test)]
mod descriptor_args_tests {
    use super::DESCRIBE;
    /// Every advertised input reaches the command line, and every command-line token is
    /// advertised -- for the main operation and each `tools[]` entry. `vyges mcp` builds the
    /// argv from these and refuses an argument the template would drop; 0.1.51 shipped inputs
    /// that never arrived (ifp's die area, ppl's layers, fin's rules).
    #[test]
    fn every_advertised_input_reaches_the_command_line() {
        use std::collections::BTreeSet;
        let d: serde_json::Value = serde_json::from_str(DESCRIBE).expect("descriptor is valid JSON");
        let mut ops = vec![d.clone()];
        ops.extend(d["tools"].as_array().cloned().unwrap_or_default());
        for op in &ops {
            let inv = &op["invocation"];
            let mut used: BTreeSet<String> = inv["args_template"]
                .as_array()
                .expect("an args_template")
                .iter()
                .filter_map(|t| t.as_str())
                .filter(|t| t.starts_with('{') && t.ends_with('}'))
                .map(|t| t[1..t.len() - 1].to_string())
                .collect();
            if let Some(o) = inv.get("optional") {
                let o = o.as_array().expect("invocation.optional is an array of {arg, flag}");
                used.extend(o.iter().map(|x| x["arg"].as_str().expect("an arg").to_string()));
            }
            let props: BTreeSet<String> = op["inputs"]["properties"]
                .as_object()
                .expect("inputs.properties")
                .keys()
                .cloned()
                .collect();
            assert_eq!(used, props, "{}: command line vs advertised inputs", op["name"]);
        }
    }
}

/// A fresh estimate's first-scene parasitics and a fresh simulation's constants.
type FreshTiming = (HashMap<String, vyges_sta::graph::NetParasitics>, HashMap<String, bool>);

/// The timer state `repair_clock_nets` hands the latency balancer (see `CliDesign::held_timing`).
struct HeldTiming {
    parasitics: HashMap<String, vyges_sta::graph::NetParasitics>,
    constants: HashMap<String, bool>,
}

/// `VYGES_CTS_CHECK_HELD`: the clock arrival table read off the repair's graph against one from a
/// graph timed whole — the same sinks, each with the same arrivals (bit for bit) and nets in order.
fn check_arrival_tables(held: &HashMap<String, Vec<(f32, String)>>, fresh: &HashMap<String, Vec<(f32, String)>>) -> Result<(), String> {
    let same = |a: &[(f32, String)], b: &[(f32, String)]| a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.0.to_bits() == y.0.to_bits() && x.1 == y.1);
    let mut differ: Vec<&String> = fresh.iter().filter(|(p, v)| held.get(*p).is_some_and(|h| !same(h, v))).map(|(p, _)| p).collect();
    differ.sort();
    let missing = fresh.keys().filter(|p| !held.contains_key(*p)).count();
    let extra = held.keys().filter(|p| !fresh.contains_key(*p)).count();
    eprintln!("VYGCTS|check_arrivals|fresh {}|held {}|missing {missing}|extra {extra}|differ {}|{:?}", fresh.len(), held.len(), differ.len(), differ.iter().take(5).collect::<Vec<_>>());
    if !differ.is_empty() || missing > 0 || extra > 0 {
        return Err(format!("held clock arrivals: differ from a graph timed whole ({missing} sinks missing, {extra} extra, {} differing)", differ.len()));
    }
    Ok(())
}

/// `VYGES_CTS_CHECK_HELD`: the held state against a fresh estimate and simulation — the same
/// constants, the same nets, each with the same network. (A held set without the nets the repair
/// left invalid fails here: 60 nets missing on the repair_clock_nets case.)
fn check_held(h: &HeldTiming, fresh: &HashMap<String, vyges_sta::graph::NetParasitics>, constants: &HashMap<String, bool>) -> Result<(), String> {
    if &h.constants != constants {
        return Err(format!("held timing: the constants differ from a fresh simulation ({} held, {} fresh)", h.constants.len(), constants.len()));
    }
    let differ: Vec<&String> = fresh.iter().filter(|(n, p)| h.parasitics.get(*n).is_some_and(|q| format!("{q:?}") != format!("{p:?}"))).map(|(n, _)| n).take(5).collect();
    let missing = fresh.keys().filter(|n| !h.parasitics.contains_key(*n)).count();
    let extra = h.parasitics.keys().filter(|n| !fresh.contains_key(*n)).count();
    eprintln!("VYGCTS|check_held|fresh {}|held {}|missing {missing}|extra {extra}|differ {:?}", fresh.len(), h.parasitics.len(), differ);
    if !differ.is_empty() || missing > 0 || extra > 0 {
        return Err(format!("held timing: parasitics differ from a fresh estimate ({missing} nets missing, {extra} extra, differing {differ:?})"));
    }
    Ok(())
}
