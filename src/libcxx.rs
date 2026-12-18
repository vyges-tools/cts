// SPDX-License-Identifier: Apache-2.0
//! The LLVM C++ library's `std::nth_element` (Apache-2.0 WITH LLVM-exception), whose exact
//! permutation it reproduces — the reference links libc++ (22.1.8), and the order it leaves the
//! elements in is an input to what follows (the clock gate split takes its parts from it).
//!
//! Copied from vyges-tools-drt `src/rtree.rs` (its R-tree packing uses the same selection, proven
//! against the reference there): median of three, a guarded partition that keeps equal elements
//! right of the pivot, an early return when a side is already sorted, selection sort for 7 or
//! fewer.

/// Sorts three positions; whether anything moved.
fn sort3<E>(v: &mut [E], x: usize, y: usize, z: usize, less: &impl Fn(&E, &E) -> bool) -> bool {
    if !less(&v[y], &v[x]) {
        if !less(&v[z], &v[y]) {
            return false;
        }
        v.swap(y, z);
        if less(&v[y], &v[x]) {
            v.swap(x, y);
        }
        return true;
    }
    if less(&v[z], &v[y]) {
        v.swap(x, z);
        return true;
    }
    v.swap(x, y);
    if less(&v[z], &v[y]) {
        v.swap(y, z);
    }
    true
}

fn selection_sort<E>(v: &mut [E], first: usize, last: usize, less: &impl Fn(&E, &E) -> bool) {
    let mut f = first;
    while f != last - 1 {
        let mut m = f;
        for i in f + 1..last {
            if less(&v[i], &v[m]) {
                m = i;
            }
        }
        if m != f {
            v.swap(f, m);
        }
        f += 1;
    }
}

/// Puts the element that belongs at `nth` there, smaller ones before it and the rest after —
/// in one exact permutation: median of three, a guarded partition that keeps equal elements
/// right of the pivot, an early return when a side is already sorted, selection sort for 7 or
/// fewer. (The permutation is the one the LLVM C++ library's `nth_element` produces.)
pub fn nth_element<E>(v: &mut [E], nth: usize, less: impl Fn(&E, &E) -> bool) {
    let (mut first, mut last) = (0usize, v.len());
    loop {
        if nth == last {
            return;
        }
        let len = last - first;
        match len {
            0 | 1 => return,
            2 => {
                if less(&v[last - 1], &v[first]) {
                    v.swap(first, last - 1);
                }
                return;
            }
            3 => {
                sort3(v, first, first + 1, last - 1, &less);
                return;
            }
            _ => {}
        }
        if len <= 7 {
            selection_sort(v, first, last, &less);
            return;
        }
        let mut m = first + len / 2;
        let lm1 = last - 1;
        let mut swaps = u32::from(sort3(v, first, m, lm1, &less));
        let mut i = first;
        let mut j = lm1;
        if !less(&v[i], &v[m]) {
            // The first equals the pivot: look for a guard for the downward scan.
            let found = loop {
                j -= 1;
                if i == j {
                    break false;
                }
                if less(&v[j], &v[m]) {
                    break true;
                }
            };
            if found {
                v.swap(i, j);
                swaps += 1;
            } else {
                // Everything is at least the first: split off the elements equal to it.
                i += 1;
                j = last - 1;
                if !less(&v[first], &v[j]) {
                    loop {
                        if i == j {
                            return;
                        } else if less(&v[first], &v[i]) {
                            v.swap(i, j);
                            swaps += 1;
                            i += 1;
                            break;
                        }
                        i += 1;
                    }
                }
                if i == j {
                    return;
                }
                loop {
                    while !less(&v[first], &v[i]) {
                        i += 1;
                    }
                    loop {
                        j -= 1;
                        if !less(&v[first], &v[j]) {
                            break;
                        }
                    }
                    if i >= j {
                        break;
                    }
                    v.swap(i, j);
                    swaps += 1;
                    i += 1;
                }
                if nth < i {
                    return;
                }
                first = i;
                continue;
            }
        }
        i += 1;
        if i < j {
            loop {
                while less(&v[i], &v[m]) {
                    i += 1;
                }
                loop {
                    j -= 1;
                    if less(&v[j], &v[m]) {
                        break;
                    }
                }
                if i >= j {
                    break;
                }
                v.swap(i, j);
                swaps += 1;
                if m == i {
                    m = j;
                }
                i += 1;
            }
        }
        if i != m && less(&v[m], &v[i]) {
            v.swap(i, m);
            swaps += 1;
        }
        if nth == i {
            return;
        }
        if swaps == 0 {
            // Perfectly partitioned: the side holding `nth` may already be sorted.
            let (from, to) = if nth < i { (first, i) } else { (i, last) };
            let (mut j2, mut m2) = (from, from);
            let sorted = loop {
                j2 += 1;
                if j2 == to {
                    break true;
                }
                if less(&v[j2], &v[m2]) {
                    break false;
                }
                m2 = j2;
            };
            if sorted {
                return;
            }
        }
        if nth < i {
            last = i;
        } else {
            first = i + 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nth_element_partitions() {
        let base: Vec<i32> = (0..40).map(|i| (i * 7919) % 23).collect();
        for nth in 0..base.len() {
            let mut v = base.clone();
            nth_element(&mut v, nth, |a, b| a < b);
            let mut s = base.clone();
            s.sort();
            assert_eq!(v[nth], s[nth]);
            assert!(v[..nth].iter().all(|&x| x <= v[nth]) && v[nth + 1..].iter().all(|&x| x >= v[nth]));
        }
    }

    // Rule (libc++): 7 or fewer elements are selection-sorted, each step taking the FIRST minimum,
    // so equal keys come out in a particular order — not the input order.
    #[test]
    fn small_ranges_take_the_first_minimum() {
        let mut v = vec![(2, 'a'), (1, 'b'), (2, 'c'), (1, 'd'), (0, 'e')];
        nth_element(&mut v, 2, |a, b| a.0 < b.0);
        assert_eq!(v, vec![(0, 'e'), (1, 'b'), (1, 'd'), (2, 'c'), (2, 'a')]);
    }
}
