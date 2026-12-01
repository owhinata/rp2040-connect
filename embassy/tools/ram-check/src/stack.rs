// SPDX-License-Identifier: MIT
//! The static estimate of the stack at one level of the interrupt nesting:
//! the deepest chain of calls from the level's handlers over a call graph
//! whose nodes are the functions and whose edges are the calls with the
//! caller's stack at each.
//!
//! A cycle of calls (recursion, or an indirect call whose possible
//! targets lead back) has no depth by itself: its strongly connected
//! component must be bounded by `recursion` lines of hot_path.txt (how
//! many times a function of it may be on the stack at once; see
//! [`depths`]); a function whose frame the analysis of its control flow
//! could not find must be bounded by a `frame` line. Without the lines
//! the estimate fails.

use std::collections::BTreeMap;

/// A call (or the calls of one indirect site) of a function.
#[derive(Debug, Clone, Default)]
pub struct Site {
    /// The bytes the caller has on the stack at the call.
    pub offset: u64,
    /// The functions it may reach.
    pub callees: Vec<usize>,
    /// The bytes counted for a call into the boot ROM it may make (0:
    /// none).
    pub rom: u64,
}

/// One function of the graph.
#[derive(Debug, Clone, Default)]
pub struct Node {
    /// The most bytes the function itself has on the stack.
    pub frame: u64,
    pub sites: Vec<Site>,
}

/// The result for one level.
#[derive(Debug, Default)]
pub struct Depths {
    /// The depth from each function reached (None: not reached).
    pub depth: Vec<Option<u64>>,
    /// The next function of the deepest chain from each function.
    pub best: Vec<Option<usize>>,
    /// The cyclic components reached: their functions, sorted, and how
    /// each was bounded.
    pub cycles: Vec<(Vec<usize>, Cycle)>,
    /// The component of each function in a cycle.
    pub component: Vec<Option<usize>>,
}

/// The components of the graph reachable from `roots` (Tarjan's
/// algorithm without recursion), in reverse topological order (callees
/// first).
fn components(nodes: &[Node], roots: &[usize]) -> Vec<Vec<usize>> {
    let n = nodes.len();
    let mut index = vec![usize::MAX; n];
    let mut low = vec![0usize; n];
    let mut on_stack = vec![false; n];
    let mut stack: Vec<usize> = Vec::new();
    let mut next = 0;
    let mut out = Vec::new();
    let succ = |v: usize| -> Vec<usize> {
        let mut s: Vec<usize> = nodes[v]
            .sites
            .iter()
            .flat_map(|x| x.callees.iter().copied())
            .collect();
        s.sort();
        s.dedup();
        s
    };
    for &root in roots {
        if index[root] != usize::MAX {
            continue;
        }
        // (node, its successors, the next successor to visit)
        let mut call: Vec<(usize, Vec<usize>, usize)> = Vec::new();
        index[root] = next;
        low[root] = next;
        next += 1;
        stack.push(root);
        on_stack[root] = true;
        call.push((root, succ(root), 0));
        while let Some((v, s, i)) = call.last_mut() {
            let v = *v;
            if *i < s.len() {
                let w = s[*i];
                *i += 1;
                if index[w] == usize::MAX {
                    index[w] = next;
                    low[w] = next;
                    next += 1;
                    stack.push(w);
                    on_stack[w] = true;
                    let sw = succ(w);
                    call.push((w, sw, 0));
                } else if on_stack[w] {
                    low[v] = low[v].min(index[w]);
                }
            } else {
                call.pop();
                if let Some((u, _, _)) = call.last() {
                    low[*u] = low[*u].min(low[v]);
                }
                if low[v] == index[v] {
                    let mut comp = Vec::new();
                    loop {
                        let w = stack.pop().unwrap();
                        on_stack[w] = false;
                        comp.push(w);
                        if w == v {
                            break;
                        }
                    }
                    comp.sort();
                    out.push(comp);
                }
            }
        }
    }
    out
}

/// How a cyclic component was bounded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Cycle {
    /// By the counts of its functions (the `recursion` lines): at most
    /// `laps` of them on the stack at once in all, each lap (the path from
    /// one to the next) at most `lap` bytes.
    Bounded { laps: u64, lap: u64 },
    /// No function of it has a count.
    NoCount,
    /// The functions with a count do not break every cycle: these
    /// functions still form one.
    StillCyclic(Vec<usize>),
}

/// The depths from `roots`. `count` gives the most times a function may be
/// on the stack at once (a `recursion` line).
///
/// A cyclic component S is bounded through the functions F of it that have
/// a count, which must break all its cycles (S without F has none). A
/// chain of calls inside S then splits at each function of F into
/// segments without one, at most N = the sum of their counts after the
/// first; each segment is a path of S without F, whose depth is known. So
/// the depth from v in S is at most the larger of
/// - its deepest path that meets no function of F and leaves S, and
/// - its deepest path to a call of a function of F, plus, for each
///   function f of F, its count times its deepest path to a call of a
///   function of F, plus the most the deepest path from a function of F
///   that leaves S adds to that.
pub fn depths(nodes: &[Node], roots: &[usize], count: &dyn Fn(usize) -> Option<u64>) -> Depths {
    let n = nodes.len();
    let mut r = Depths {
        depth: vec![None; n],
        best: vec![None; n],
        cycles: Vec::new(),
        component: vec![None; n],
    };
    for comp in components(nodes, roots) {
        let cyclic = comp.len() > 1
            || nodes[comp[0]]
                .sites
                .iter()
                .any(|s| s.callees.contains(&comp[0]));
        if !cyclic {
            let f = comp[0];
            let mut d = nodes[f].frame;
            for s in &nodes[f].sites {
                d = d.max(s.offset + s.rom);
                for &c in &s.callees {
                    let dc = s.offset + r.depth[c].unwrap_or(0);
                    if dc > d {
                        d = dc;
                        r.best[f] = Some(c);
                    }
                }
            }
            r.depth[f] = Some(d);
            continue;
        }
        let ci = r.cycles.len();
        let (how, depth, best) = cyclic_depths(nodes, &comp, &r.depth, count);
        for (k, &f) in comp.iter().enumerate() {
            r.depth[f] = Some(depth[k]);
            r.best[f] = best[k];
            r.component[f] = Some(ci);
        }
        r.cycles.push((comp, how));
    }
    r
}

/// The depths from the functions of the cyclic component `comp` (see
/// [`depths`]), how it was bounded, and the deepest call that leaves it
/// from each.
#[allow(clippy::type_complexity)]
fn cyclic_depths(
    nodes: &[Node],
    comp: &[usize],
    outside: &[Option<u64>],
    count: &dyn Fn(usize) -> Option<u64>,
) -> (Cycle, Vec<u64>, Vec<Option<usize>>) {
    let pos: BTreeMap<usize, usize> = comp.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let counted: Vec<Option<u64>> = comp.iter().map(|&f| count(f).map(|c| c.max(1))).collect();
    // The deepest exit from each function (calls that leave the component).
    let mut exit = vec![0u64; comp.len()];
    let mut exit_to = vec![None; comp.len()];
    for (k, &f) in comp.iter().enumerate() {
        exit[k] = nodes[f].frame;
        for s in &nodes[f].sites {
            exit[k] = exit[k].max(s.offset + s.rom);
            for &c in &s.callees {
                if pos.contains_key(&c) {
                    continue;
                }
                let d = s.offset + outside[c].unwrap_or(0);
                if d > exit[k] || exit_to[k].is_none() {
                    exit[k] = exit[k].max(d);
                    exit_to[k] = Some(c);
                }
            }
        }
    }
    let unbounded = |how| {
        let d: Vec<u64> = exit.clone();
        (how, d, exit_to.clone())
    };
    let laps: u64 = counted.iter().flatten().sum();
    if laps == 0 {
        return unbounded(Cycle::NoCount);
    }
    // seg_f: to a call of a counted function; seg_x: to an exit, through
    // no counted function. Over the component without the counted
    // functions, which must be acyclic: post-order with colours.
    let mut seg_f: Vec<Option<u64>> = vec![None; comp.len()];
    let mut seg_x: Vec<Option<u64>> = vec![None; comp.len()];
    let mut colour = vec![0u8; comp.len()];
    for start in 0..comp.len() {
        if seg_f[start].is_some() {
            continue;
        }
        // (index, is the node's children done)
        let mut stack: Vec<(usize, bool)> = vec![(start, false)];
        while let Some((k, done)) = stack.pop() {
            let f = comp[k];
            let inner = |c: usize| pos.get(&c).copied();
            if !done {
                if colour[k] == 2 {
                    continue;
                }
                colour[k] = 1;
                stack.push((k, true));
                for s in &nodes[f].sites {
                    for &c in &s.callees {
                        let Some(j) = inner(c) else { continue };
                        if counted[j].is_some() {
                            continue;
                        }
                        match colour[j] {
                            0 => stack.push((j, false)),
                            1 => {
                                // A cycle through no counted function.
                                let still: Vec<usize> = comp
                                    .iter()
                                    .enumerate()
                                    .filter(|&(i, _)| colour[i] == 1 && counted[i].is_none())
                                    .map(|(_, &g)| g)
                                    .collect();
                                return unbounded(Cycle::StillCyclic(still));
                            }
                            _ => {}
                        }
                    }
                }
                continue;
            }
            if colour[k] == 2 {
                continue;
            }
            let mut f_depth = nodes[f].frame;
            let mut x_depth = exit[k];
            for s in &nodes[f].sites {
                for &c in &s.callees {
                    let Some(j) = inner(c) else { continue };
                    if counted[j].is_some() {
                        f_depth = f_depth.max(s.offset);
                    } else {
                        f_depth = f_depth.max(s.offset + seg_f[j].unwrap_or(0));
                        x_depth = x_depth.max(s.offset + seg_x[j].unwrap_or(0));
                    }
                }
            }
            seg_f[k] = Some(f_depth);
            seg_x[k] = Some(x_depth);
            colour[k] = 2;
        }
    }
    let seg_f: Vec<u64> = seg_f.into_iter().map(|v| v.unwrap_or(0)).collect();
    let seg_x: Vec<u64> = seg_x.into_iter().map(|v| v.unwrap_or(0)).collect();
    // Each occurrence of a counted function f starts a segment of at most
    // seg_f(f) bytes, the last one at most seg_x(f).
    let laps_bytes: u64 = (0..comp.len())
        .filter_map(|k| counted[k].map(|n| n * seg_f[k]))
        .sum();
    let last = (0..comp.len())
        .filter(|&k| counted[k].is_some())
        .map(|k| seg_x[k].saturating_sub(seg_f[k]))
        .max()
        .unwrap_or(0);
    let depth: Vec<u64> = (0..comp.len())
        .map(|k| seg_x[k].max(seg_f[k] + laps_bytes + last))
        .collect();
    let lap = (0..comp.len())
        .filter(|&k| counted[k].is_some())
        .map(|k| seg_f[k].max(seg_x[k]))
        .max()
        .unwrap_or(0);
    (Cycle::Bounded { laps, lap }, depth, exit_to)
}
