//! Exact distance between two triangle surfaces, with a tree of bounding
//! boxes over each: what decides a pair of convex pieces whose hulls
//! come within a few millimetres, where a hull is fuller than its mesh.

use glam::{DAffine3, DVec3};

/// Triangles in a binary tree of bounding boxes.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TriTree {
    tris: Vec<[DVec3; 3]>,
    /// Each triangle's box: centre and half sizes.
    boxes: Vec<(DVec3, DVec3)>,
    nodes: Vec<Node>,
}

#[derive(Clone, Debug, PartialEq)]
struct Node {
    /// The box around its triangles, in the tree's frame: centre and half
    /// sizes; and the radius of the sphere around that box.
    centre: DVec3,
    half: DVec3,
    radius: f64,
    /// Leaf: `tris[a..b]`; inner: children `a` and `b`.
    leaf: bool,
    a: u32,
    b: u32,
}

/// Triangles per leaf, at most.
const LEAF: usize = 4;

/// Pairs of triangles one distance query measures, at most (a few
/// hundred microseconds).
const BUDGET: usize = 8192;

/// Longest triangle edge (m) in a tree.
const EDGE_M: f64 = 0.008;

impl TriTree {
    /// The tree over `tris`, split until no edge is longer than
    /// [`EDGE_M`] (small triangles have tight boxes).
    pub(crate) fn new(tris: Vec<[DVec3; 3]>) -> Self {
        let mut todo = tris;
        let mut tris = Vec::with_capacity(todo.len());
        while let Some(t) = todo.pop() {
            let e = [0, 1, 2].map(|k| t[k].distance_squared(t[(k + 1) % 3]));
            let k = (0..3).max_by(|&a, &b| e[a].total_cmp(&e[b])).unwrap_or(0);
            if e[k] <= EDGE_M * EDGE_M {
                tris.push(t);
                continue;
            }
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let m = 0.5 * (a + b);
            todo.push([a, m, c]);
            todo.push([m, b, c]);
        }
        let mut nodes = Vec::new();
        if !tris.is_empty() {
            let n = tris.len();
            build(&mut tris, 0, n, &mut nodes);
        }
        let boxes = tris.iter().map(triangle_box).collect();
        Self { tris, boxes, nodes }
    }

    /// A lower bound (m) on the distance between this surface and `other`
    /// placed by `pose` in this one's frame, at least `floor` (a lower
    /// bound already known, such as the hulls'), at most `cap`, and within
    /// `0.2 mm + 10 %` of the distance unless that would take more than
    /// [`BUDGET`] pairs of triangles: 0 where they cross. Infinite with no
    /// triangles.
    pub(crate) fn distance(
        &self,
        other: &Self,
        pose: &DAffine3,
        floor: f64,
        cap: f64,
        seed: &mut Option<(u32, u32)>,
    ) -> f64 {
        // no distance is negative: two surfaces within the tolerance of
        // touching are found touching at once
        self.distance_within(other, pose, floor.max(0.0), cap, 2e-4, 0.1, BUDGET, seed)
    }

    /// [`Self::distance`], within `abs + rel * distance` of the distance
    /// (0, 0: exact) after at most `budget` pairs of triangles.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn distance_within(
        &self,
        other: &Self,
        pose: &DAffine3,
        floor: f64,
        cap: f64,
        abs: f64,
        rel: f64,
        budget: usize,
        seed: &mut Option<(u32, u32)>,
    ) -> f64 {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return f64::INFINITY;
        }
        // boxes: `other`'s turned into this frame and boxed again there
        let turn = glam::DMat3::from_cols(
            pose.matrix3.x_axis.abs(),
            pose.matrix3.y_axis.abs(),
            pose.matrix3.z_axis.abs(),
        );
        let lower = |i: u32, j: u32| {
            let (a, b) = (&self.nodes[i as usize], &other.nodes[j as usize]);
            let gap = (a.centre - pose.transform_point3(b.centre)).abs() - a.half - turn * b.half;
            gap.max(DVec3::ZERO).length()
        };
        // nearest pair of nodes first
        let key = |d: f64| Reverse(Near(d));
        let mut heap = BinaryHeap::new();
        heap.push((key(lower(0, 0)), 0u32, 0u32));
        let mut best = cap;
        let mut tests = 0;
        let mut placed: Vec<([DVec3; 3], (DVec3, DVec3))> = Vec::with_capacity(LEAF);
        // the nearest triangles of leaves `i` and `j`, where they could be
        // nearer than `best`
        let mut measure = |i: u32, j: u32, best: &mut f64, tests: &mut usize| -> bool {
            let (a, b) = (&self.nodes[i as usize], &other.nodes[j as usize]);
            placed.clear();
            placed.extend((b.a as usize..b.b as usize).map(|k| {
                let t = other.tris[k].map(|p| pose.transform_point3(p));
                (t, triangle_box(&t))
            }));
            let before = *best;
            for k in a.a as usize..a.b as usize {
                let (cs, hs) = self.boxes[k];
                for (t, (ct, ht)) in &placed {
                    // only triangles whose boxes could be nearer
                    let gap = (cs - *ct).abs() - hs - *ht;
                    if gap.max(DVec3::ZERO).length_squared() < best.max(0.0).powi(2) {
                        *tests += 1;
                        *best = best.min(triangle_distance(&self.tris[k], t));
                    }
                }
            }
            *best < before
        };
        // where the nearest triangles were last time: a near `best` at once
        if let Some((i, j)) = *seed {
            let leaf = |n: &[Node], k: u32| n.get(k as usize).is_some_and(|n| n.leaf);
            if leaf(&self.nodes, i) && leaf(&other.nodes, j) {
                measure(i, j, &mut best, &mut tests);
            } else {
                *seed = None;
            }
        }
        let result = loop {
            let Some((_, i, j)) = heap.pop() else {
                break best;
            };
            let l = lower(i, j);
            let slack = abs + rel * best.max(0.0);
            if l >= best - slack {
                // nothing left can be much nearer than what was found
                break best.min(l.max(best - slack));
            }
            if best <= floor + slack || tests >= budget {
                // no better than the floor, or out of time: everything
                // left is at least `l` away
                break best.min(l);
            }
            let (a, b) = (&self.nodes[i as usize], &other.nodes[j as usize]);
            let children: [(u32, u32); 2] = match (a.leaf, b.leaf) {
                (true, true) => {
                    if measure(i, j, &mut best, &mut tests) {
                        *seed = Some((i, j));
                    }
                    if best <= 0.0 {
                        break 0.0;
                    }
                    continue;
                }
                // open the larger box (or the only inner one)
                (false, true) => [(a.a, j), (a.b, j)],
                (true, false) => [(i, b.a), (i, b.b)],
                (false, false) if a.radius >= b.radius => [(a.a, j), (a.b, j)],
                (false, false) => [(i, b.a), (i, b.b)],
            };
            for (x, y) in children {
                let l = lower(x, y);
                if l < best {
                    heap.push((key(l), x, y));
                }
            }
        };
        result.max(floor)
    }
}

/// The box around a triangle: centre and half sizes.
fn triangle_box(t: &[DVec3; 3]) -> (DVec3, DVec3) {
    let (lo, hi) = (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]));
    ((lo + hi) / 2.0, (hi - lo) / 2.0)
}

/// A distance ordered by [`f64::total_cmp`], for the heap.
#[derive(PartialEq)]
struct Near(f64);

impl Eq for Near {}

impl PartialOrd for Near {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Near {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

fn build(tris: &mut [[DVec3; 3]], lo: usize, hi: usize, nodes: &mut Vec<Node>) -> u32 {
    let part = &mut tris[lo..hi];
    let (mut min, mut max) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for p in part.iter().flatten() {
        min = min.min(*p);
        max = max.max(*p);
    }
    let centre = (min + max) / 2.0;
    let half = (max - min) / 2.0;
    let radius = part
        .iter()
        .flatten()
        .map(|p| p.distance(centre))
        .fold(0.0, f64::max);
    let k = nodes.len() as u32;
    nodes.push(Node {
        centre,
        half,
        radius,
        leaf: true,
        a: lo as u32,
        b: hi as u32,
    });
    if hi - lo > LEAF {
        // halve at the median along the longest side
        let size = max - min;
        let axis = if size.x >= size.y && size.x >= size.z {
            0
        } else if size.y >= size.z {
            1
        } else {
            2
        };
        let mid = (hi - lo) / 2;
        part.select_nth_unstable_by(mid, |s, t| {
            let c = |t: &[DVec3; 3]| t[0][axis] + t[1][axis] + t[2][axis];
            c(s).total_cmp(&c(t))
        });
        let a = build(tris, lo, lo + mid, nodes);
        let b = build(tris, lo + mid, hi, nodes);
        nodes[k as usize] = Node {
            centre,
            half,
            radius,
            leaf: false,
            a,
            b,
        };
    }
    k
}

/// Distance between two triangles: 0 when they cross, else the least of
/// their edge–edge and vertex–face distances.
pub(crate) fn triangle_distance(s: &[DVec3; 3], t: &[DVec3; 3]) -> f64 {
    for (x, y) in [(s, t), (t, s)] {
        for k in 0..3 {
            if segment_crosses(x[k], x[(k + 1) % 3], y) {
                return 0.0;
            }
        }
    }
    let mut d = f64::INFINITY;
    for i in 0..3 {
        d = d
            .min(crate::mesh::point_triangle_distance(s[i], t))
            .min(crate::mesh::point_triangle_distance(t[i], s));
        for j in 0..3 {
            d = d.min(segment_distance(s[i], s[(i + 1) % 3], t[j], t[(j + 1) % 3]));
        }
    }
    d
}

/// Whether segment `p`–`q` passes through triangle `t` (Möller–Trumbore;
/// a segment in the triangle's plane does not count, its edges meet the
/// triangle's then).
fn segment_crosses(p: DVec3, q: DVec3, t: &[DVec3; 3]) -> bool {
    let dir = q - p;
    let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
    let h = dir.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-18 {
        return false;
    }
    let inv = 1.0 / det;
    let s = p - t[0];
    let u = inv * s.dot(h);
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qv = s.cross(e1);
    let v = inv * dir.dot(qv);
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    (0.0..=1.0).contains(&(inv * e2.dot(qv)))
}

/// Distance between segments `p1`–`q1` and `p2`–`q2` (Ericson,
/// "Real-Time Collision Detection", 5.1.9).
fn segment_distance(p1: DVec3, q1: DVec3, p2: DVec3, q2: DVec3) -> f64 {
    let (d1, d2, r) = (q1 - p1, q2 - p2, p1 - p2);
    let (a, e, f) = (d1.length_squared(), d2.length_squared(), d2.dot(r));
    let (s, t);
    if a <= 1e-24 && e <= 1e-24 {
        return r.length();
    }
    if a <= 1e-24 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= 1e-24 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let s0 = if denom > 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            } else {
                t = t0;
                s = s0;
            }
        }
    }
    (p1 + d1 * s).distance(p2 + d2 * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use robot_foresight::SplitMix64;

    fn random_triangle(rng: &mut SplitMix64, at: DVec3) -> [DVec3; 3] {
        let mut p = || {
            at + DVec3::new(
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
            )
        };
        [p(), p(), p()]
    }

    /// Smallest distance between points sampled densely on both triangles.
    fn sampled_distance(s: &[DVec3; 3], t: &[DVec3; 3]) -> f64 {
        let pts = |x: &[DVec3; 3]| {
            let n = 40;
            let mut v = Vec::new();
            for i in 0..=n {
                for j in 0..=n - i {
                    let (u, w) = (i as f64 / n as f64, j as f64 / n as f64);
                    v.push(x[0] + (x[1] - x[0]) * u + (x[2] - x[0]) * w);
                }
            }
            v
        };
        let (a, b) = (pts(s), pts(t));
        a.iter()
            .flat_map(|p| b.iter().map(move |q| p.distance(*q)))
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn triangle_distance_is_the_closest_sampled_pair() {
        let mut rng = SplitMix64::new(3);
        for k in 0..200 {
            let s = random_triangle(&mut rng, DVec3::ZERO);
            let t = random_triangle(&mut rng, DVec3::new(0.0, 0.0, 0.01 * k as f64));
            let (d, sampled) = (triangle_distance(&s, &t), sampled_distance(&s, &t));
            // never more than the true distance; close to the sampled one
            assert!(d <= sampled + 1e-9, "{d} > {sampled}");
            assert!(sampled - d < 0.08, "{d} far below {sampled}");
        }
    }

    #[test]
    fn the_tree_finds_the_brute_force_distance() {
        let mut rng = SplitMix64::new(4);
        let soup = |rng: &mut SplitMix64, n: usize| -> Vec<[DVec3; 3]> {
            (0..n)
                .map(|_| {
                    let at = DVec3::new(
                        rng.uniform(-0.3, 0.3),
                        rng.uniform(-0.3, 0.3),
                        rng.uniform(-0.3, 0.3),
                    );
                    random_triangle(rng, at).map(|p| at + (p - at) * 0.01)
                })
                .collect()
        };
        for k in 0..20 {
            let (a, b) = (soup(&mut rng, 150), soup(&mut rng, 120));
            let pose = DAffine3::from_rotation_translation(
                glam::DQuat::from_rotation_z(0.3 * k as f64),
                DVec3::new(0.2 + 0.04 * k as f64, 0.0, 0.0),
            );
            let brute = a
                .iter()
                .flat_map(|s| {
                    b.iter()
                        .map(|t| triangle_distance(s, &t.map(|p| pose.transform_point3(p))))
                })
                .fold(f64::INFINITY, f64::min);
            let (ta, tb) = (TriTree::new(a), TriTree::new(b));
            let mut seed = None;
            let tree = ta.distance_within(
                &tb,
                &pose,
                f64::NEG_INFINITY,
                f64::INFINITY,
                0.0,
                0.0,
                usize::MAX,
                &mut seed,
            );
            // started from the nearest leaves found, the same distance
            assert!(seed.is_some());
            let again = ta.distance_within(
                &tb,
                &pose,
                f64::NEG_INFINITY,
                f64::INFINITY,
                0.0,
                0.0,
                usize::MAX,
                &mut seed,
            );
            assert!((again - tree).abs() < 1e-15);
            let quick = ta.distance_within(
                &tb,
                &pose,
                f64::NEG_INFINITY,
                f64::INFINITY,
                2e-4,
                0.1,
                usize::MAX,
                &mut None,
            );
            let capped = ta.distance_within(
                &tb,
                &pose,
                f64::NEG_INFINITY,
                0.05,
                2e-4,
                0.1,
                usize::MAX,
                &mut None,
            );
            assert!(
                capped <= brute.min(0.05) + 1e-12
                    && capped >= brute.min(0.05) - 2e-4 - 0.1 * brute.min(0.05)
            );
            assert!(
                quick <= brute + 1e-12 && quick >= brute - 2e-4 - 0.1 * brute,
                "{quick} vs {brute}"
            );
            assert!((tree - brute).abs() < 1e-12, "{tree} vs {brute}");
        }
    }
}
