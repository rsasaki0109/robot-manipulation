//! Convex hull collision geometry and the GJK distance between hulls.

use std::cell::Cell;

use glam::{DAffine3, DVec3};
use serde::{Deserialize, Serialize};

/// A convex polytope fixed to one link, given by its vertices in the link's
/// frame (the solid is their convex hull).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ConvexHull {
    /// Link, numbered as [`crate::Capsule::link`].
    pub link: usize,
    /// Name of the URDF link it came from.
    #[serde(default)]
    pub link_name: String,
    /// Vertices (m).
    pub vertices_m: Vec<DVec3>,
    /// For each vertex, the vertices it shares an edge of the hull with,
    /// which lets distance queries walk the surface instead of scanning
    /// every vertex. Empty: they scan.
    #[serde(default)]
    pub neighbors: Vec<Vec<u32>>,
    /// The triangles of the surface (vertex indices), for drawing it.
    #[serde(default)]
    pub faces: Vec<[u32; 3]>,
    /// The entry of [`crate::SerialChain::capsules`] that stands for this
    /// hull alone (a convex piece of a mesh in the capsule around it), if
    /// any: a self-collision pair of two such capsules is then refined
    /// with the distance between their two hulls, not between all the
    /// hulls of their links.
    #[serde(default)]
    pub capsule: Option<usize>,
    #[serde(skip)]
    bounds: std::sync::OnceLock<(DVec3, f64)>,
    #[serde(skip)]
    clusters: std::sync::OnceLock<Clusters>,
    #[serde(skip)]
    farthest: std::sync::OnceLock<f64>,
    #[serde(skip)]
    local_box: std::sync::OnceLock<(DVec3, DVec3)>,
    /// The mesh triangles inside the hull, when it is a piece of a mesh:
    /// two pieces whose hulls come within [`SURFACE_REFINE_M`] are judged
    /// by the distance between their triangles.
    #[serde(skip)]
    surface: Option<std::sync::Arc<crate::tri::TriTree>>,
}

/// Hull distance (m) below which two pieces that carry their mesh's
/// triangles are judged by those (a piece's hull stands up to 5 mm off
/// its surface).
pub(crate) const SURFACE_REFINE_M: f64 = 0.001;

/// The most (m) a distance between surfaces is worked out to.
pub(crate) const SURFACE_CAP_M: f64 = 0.002;

/// The vertices of a hull in small groups, each with a sphere around it,
/// so a support scan can pass over the groups that cannot hold a better
/// vertex than the best found so far.
#[derive(Clone, Debug, Default, PartialEq)]
struct Clusters {
    /// Vertex indices, group by group.
    order: Vec<u32>,
    /// Each group: the centre and radius (m) of its sphere and its range
    /// in `order`.
    groups: Vec<(DVec3, f64, u32, u32)>,
}

/// Vertices per group of [`Clusters`], at most.
const CLUSTER: usize = 16;

impl Clusters {
    fn of(v: &[DVec3]) -> Self {
        let mut order: Vec<u32> = (0..v.len() as u32).collect();
        let mut groups = Vec::new();
        // halve along the longest side of the box, at the median, down to
        // groups of CLUSTER
        let mut stack = vec![(0, order.len())];
        while let Some((a, b)) = stack.pop() {
            let part = &mut order[a..b];
            if part.len() <= CLUSTER {
                let n = part.len().max(1) as f64;
                let c = part.iter().map(|&i| v[i as usize]).sum::<DVec3>() / n;
                let r = part
                    .iter()
                    .map(|&i| v[i as usize].distance(c))
                    .fold(0.0, f64::max);
                groups.push((c, r, a as u32, b as u32));
                continue;
            }
            let (lo, hi) = part.iter().fold(
                (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
                |(lo, hi), &i| (lo.min(v[i as usize]), hi.max(v[i as usize])),
            );
            let side = hi - lo;
            let axis = if side.x >= side.y && side.x >= side.z {
                0
            } else if side.y >= side.z {
                1
            } else {
                2
            };
            let mid = part.len() / 2;
            part.select_nth_unstable_by(mid, |&i, &j| {
                v[i as usize][axis].total_cmp(&v[j as usize][axis])
            });
            stack.push((a, a + mid));
            stack.push((a + mid, b));
        }
        Self { order, groups }
    }

    /// The index of a vertex of `v` furthest along `d`, starting from
    /// vertex `start`: exact, as a full scan.
    fn support(&self, v: &[DVec3], d: DVec3, start: usize) -> usize {
        let mut best = start;
        let mut best_dot = v[start].dot(d);
        let len = d.length();
        for &(c, r, a, b) in &self.groups {
            // no vertex of the group reaches past its sphere (with a hair
            // for the rounding of the centre, radius and dot products)
            if c.dot(d) + r * len + 1e-12 * (1.0 + len) <= best_dot {
                continue;
            }
            for &i in &self.order[a as usize..b as usize] {
                let x = v[i as usize].dot(d);
                if x > best_dot {
                    best_dot = x;
                    best = i as usize;
                }
            }
        }
        best
    }
}

impl ConvexHull {
    /// A hull from its vertices and the triangles of its surface (vertex
    /// indices), from which [`Self::neighbors`] is built.
    ///
    /// # Panics
    ///
    /// When a triangle names a vertex out of range.
    #[must_use]
    pub fn new(link: usize, link_name: &str, vertices_m: Vec<DVec3>, faces: &[[usize; 3]]) -> Self {
        let mut neighbors: Vec<Vec<u32>> = vec![Vec::new(); vertices_m.len()];
        for f in faces {
            for (i, j) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
                for (x, y) in [(i, j), (j, i)] {
                    let y = y as u32;
                    if !neighbors[x].contains(&y) {
                        neighbors[x].push(y);
                    }
                }
            }
        }
        if faces.is_empty() {
            neighbors.clear();
        }
        Self {
            link,
            link_name: link_name.to_owned(),
            vertices_m,
            neighbors,
            faces: faces.iter().map(|f| f.map(|i| i as u32)).collect(),
            capsule: None,
            bounds: std::sync::OnceLock::new(),
            clusters: std::sync::OnceLock::new(),
            farthest: std::sync::OnceLock::new(),
            local_box: std::sync::OnceLock::new(),
            surface: None,
        }
    }

    /// Gives the hull the mesh triangles it holds (in the link's frame),
    /// which then decide its distance to another such hull near contact.
    /// Every triangle must lie in the hull.
    pub(crate) fn set_surface(&mut self, triangles: Vec<[DVec3; 3]>) {
        self.surface = Some(std::sync::Arc::new(crate::tri::TriTree::new(triangles)));
    }

    /// A lower bound (m), between `floor` and `cap`, on the distance
    /// between the surfaces of this hull at `pose` and `other` at
    /// `other_pose`, when both have one ([`Self::set_surface`]), starting
    /// from the leaves `seed` names and leaving there the nearest found.
    pub(crate) fn surface_distance(
        &self,
        pose: &DAffine3,
        other: &Self,
        other_pose: &DAffine3,
        floor: f64,
        cap: f64,
        seed: &mut Option<(u32, u32)>,
    ) -> Option<f64> {
        let (a, b) = (self.surface.as_ref()?, other.surface.as_ref()?);
        Some(a.distance(b, &(pose.inverse() * *other_pose), floor, cap, seed))
    }

    /// Centre and radius (m) of a sphere around the vertices, in the
    /// link's frame.
    pub(crate) fn bounding_sphere(&self) -> (DVec3, f64) {
        *self.bounds.get_or_init(|| self.compute_bounding_sphere())
    }

    /// The box around the vertices in the world, with the link placed by
    /// `pose`: the box in the link's frame, turned and boxed again (centre
    /// and half sizes).
    pub(crate) fn world_box(&self, pose: &DAffine3) -> (DVec3, DVec3) {
        let (c, h) = *self.local_box.get_or_init(|| {
            let (lo, hi) = self.vertices_m.iter().fold(
                (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
                |(lo, hi), v| (lo.min(*v), hi.max(*v)),
            );
            ((lo + hi) / 2.0, (hi - lo) / 2.0)
        });
        let m = pose.matrix3;
        let turn = glam::DMat3::from_cols(m.x_axis.abs(), m.y_axis.abs(), m.z_axis.abs());
        (pose.transform_point3(c), turn * h)
    }

    /// The distance (m) of the farthest vertex from the link's origin.
    pub(crate) fn farthest_vertex_m(&self) -> f64 {
        *self.farthest.get_or_init(|| {
            self.vertices_m
                .iter()
                .map(|v| v.length())
                .fold(f64::NEG_INFINITY, f64::max)
        })
    }

    /// The index of a vertex furthest along `d` (in the link's frame),
    /// exact, starting the search from vertex `start`.
    pub(crate) fn exact_support_index(&self, d: DVec3, start: usize) -> usize {
        let v = &self.vertices_m;
        if v.len() <= 2 * CLUSTER {
            return scan(v, d).0;
        }
        self.clusters
            .get_or_init(|| Clusters::of(v))
            .support(v, d, start.min(v.len() - 1))
    }

    fn compute_bounding_sphere(&self) -> (DVec3, f64) {
        let n = self.vertices_m.len().max(1) as f64;
        let c = self.vertices_m.iter().copied().sum::<DVec3>() / n;
        let r = self
            .vertices_m
            .iter()
            .map(|v| v.distance(c))
            .fold(0.0, f64::max);
        (c, r)
    }
}

/// A hull read by [`parse_hulls`]: URDF link name, vertices, triangles.
pub(crate) type ParsedHull = (String, Vec<DVec3>, Vec<[usize; 3]>);

/// Parses hulls in the text format of `assets/panda_hulls.txt`: a line
/// `hull LINK` starts a hull of URDF link `LINK`, every following line of
/// three numbers is one of its vertices and every line `f i j k` one
/// triangle of its surface (optional); `#` starts a comment.
pub(crate) fn parse_hulls(text: &str) -> Result<Vec<ParsedHull>, String> {
    let mut out: Vec<ParsedHull> = Vec::new();
    for (k, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if let Some(name) = line.strip_prefix("hull ") {
            out.push((name.trim().to_owned(), Vec::new(), Vec::new()));
            continue;
        }
        let bad = || format!("line {}: expected `hull LINK`, `x y z` or `f i j k`", k + 1);
        let Some(last) = out.last_mut() else {
            return Err(bad());
        };
        if let Some(face) = line.strip_prefix("f ") {
            let f: Vec<usize> = face
                .split_whitespace()
                .map(str::parse)
                .collect::<Result<_, _>>()
                .map_err(|e| format!("line {}: {e}", k + 1))?;
            let &[i, j, l] = &f[..] else {
                return Err(bad());
            };
            last.2.push([i, j, l]);
            continue;
        }
        let v: Vec<f64> = line
            .split_whitespace()
            .map(str::parse)
            .collect::<Result<_, _>>()
            .map_err(|e| format!("line {}: {e}", k + 1))?;
        let &[x, y, z] = &v[..] else {
            return Err(bad());
        };
        last.1.push(DVec3::new(x, y, z));
    }
    for (name, v, f) in &out {
        if v.len() < 4 {
            return Err(format!("a hull of `{name}` has fewer than 4 vertices"));
        }
        if f.iter().flatten().any(|&i| i >= v.len()) {
            return Err(format!(
                "a hull of `{name}` has a triangle with no such vertex"
            ));
        }
    }
    Ok(out)
}

/// A convex shape by its support mapping: its point furthest along `d`.
pub(crate) trait Support {
    /// Its point furthest along `d` (may be approximate for speed).
    fn support(&self, d: DVec3) -> DVec3;

    /// Its point furthest along `d`, exactly.
    fn exact_support(&self, d: DVec3) -> DVec3 {
        self.support(d)
    }
}

/// The convex hull of a few points (support by scanning them).
pub(crate) struct Points<'a>(pub &'a [DVec3]);

impl Support for Points<'_> {
    fn support(&self, d: DVec3) -> DVec3 {
        scan(self.0, d).1
    }
}

fn scan(points: &[DVec3], d: DVec3) -> (usize, DVec3) {
    let mut best = (0, points[0]);
    let mut best_dot = best.1.dot(d);
    for (i, &p) in points.iter().enumerate().skip(1) {
        let x = p.dot(d);
        if x > best_dot {
            best = (i, p);
            best_dot = x;
        }
    }
    best
}

/// A [`ConvexHull`] placed by a rigid pose. Supports walk the surface from
/// the previous support vertex (on a convex polytope a vertex no neighbour
/// improves on is the furthest), so successive nearby directions cost a few
/// dot products. Stored vertices are rounded, so a walk can stop a hair
/// short of the furthest vertex: [`distance_from`] certifies its result
/// with [`Support::exact_support`].
pub(crate) struct PlacedHull<'a> {
    hull: &'a ConvexHull,
    pose: DAffine3,
    start: Cell<usize>,
}

impl<'a> PlacedHull<'a> {
    #[cfg(test)]
    pub(crate) fn new(hull: &'a ConvexHull, pose: DAffine3) -> Self {
        Self::starting_at(hull, pose, 0)
    }

    /// Placed, with surface walks starting at vertex `start`.
    pub(crate) fn starting_at(hull: &'a ConvexHull, pose: DAffine3, start: usize) -> Self {
        Self {
            hull,
            pose,
            start: Cell::new(start.min(hull.vertices_m.len().saturating_sub(1))),
        }
    }

    /// The vertex the last support stopped at.
    pub(crate) fn last_vertex(&self) -> usize {
        self.start.get()
    }
}

/// A quick hasher for maps keyed by small integers (indices), where the
/// standard library's DoS-resistant one costs more than the lookups.
#[derive(Default, Clone, Copy)]
pub(crate) struct IndexHasher(u64);

impl std::hash::Hasher for IndexHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u64(u64::from(b));
        }
    }
    fn write_u64(&mut self, i: u64) {
        self.0 = (self.0.rotate_left(5) ^ i).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
    fn write_usize(&mut self, i: usize) {
        self.write_u64(i as u64);
    }
}

/// A map keyed by indices, hashed with [`IndexHasher`].
pub(crate) type IndexMap<K, V> =
    std::collections::HashMap<K, V, std::hash::BuildHasherDefault<IndexHasher>>;

/// Warm starts for repeated distance queries between the same shapes in
/// nearby poses (along one motion): the last direction between each pair
/// and the last support vertex of each hull.
#[derive(Default)]
pub(crate) struct WarmStarts {
    directions: IndexMap<(usize, usize), DVec3>,
    vertices: IndexMap<usize, usize>,
    /// For a pair of hulls, the pair of leaves of their surfaces that held
    /// the nearest triangles last time.
    leaves: IndexMap<(usize, usize), (u32, u32)>,
}

impl WarmStarts {
    /// The surfaces' distance of hulls `x` and `y` of `hulls`
    /// ([`ConvexHull::surface_distance`]), starting from where it last
    /// ended for them.
    pub(crate) fn surface_distance(
        &mut self,
        hulls: &[ConvexHull],
        (x, y): (usize, usize),
        (fx, fy): (&DAffine3, &DAffine3),
        floor: f64,
        cap: f64,
    ) -> Option<f64> {
        let mut seed = self.leaves.get(&(x, y)).copied();
        let d = hulls[x].surface_distance(fx, &hulls[y], fy, floor, cap, &mut seed);
        if let Some(s) = seed {
            self.leaves.insert((x, y), s);
        }
        d
    }

    /// Hull `k` of `hulls` placed by `pose`, starting where it last ended.
    pub(crate) fn place<'a>(
        &self,
        hulls: &'a [ConvexHull],
        k: usize,
        pose: DAffine3,
    ) -> PlacedHull<'a> {
        PlacedHull::starting_at(&hulls[k], pose, self.vertices.get(&k).copied().unwrap_or(0))
    }

    /// [`distance`] between shapes keyed `key`, starting from their last
    /// direction; records where it ended.
    pub(crate) fn distance(
        &mut self,
        key: (usize, usize),
        a: &PlacedHull<'_>,
        a_index: usize,
        b: &impl Support,
        b_index: Option<(usize, &PlacedHull<'_>)>,
    ) -> f64 {
        let hint = self.directions.get(&key).copied();
        let (d, v) = distance_from(a, b, hint);
        self.directions.insert(key, v);
        self.vertices.insert(a_index, a.last_vertex());
        if let Some((k, h)) = b_index {
            self.vertices.insert(k, h.last_vertex());
        }
        d
    }
}

impl Support for PlacedHull<'_> {
    fn exact_support(&self, d: DVec3) -> DVec3 {
        let local = self.pose.matrix3.transpose() * d;
        // from where the last walk ended, which is mostly the answer
        let i = self.hull.exact_support_index(local, self.start.get());
        self.pose.transform_point3(self.hull.vertices_m[i])
    }

    fn support(&self, d: DVec3) -> DVec3 {
        // the direction in the hull's frame (the pose is rigid)
        let local = self.pose.matrix3.transpose() * d;
        let v = &self.hull.vertices_m;
        let n = &self.hull.neighbors;
        let i = if n.len() == v.len() {
            let mut i = self.start.get();
            let mut best = v[i].dot(local);
            loop {
                let mut next = i;
                for &j in &n[i] {
                    let x = v[j as usize].dot(local);
                    if x > best {
                        best = x;
                        next = j as usize;
                    }
                }
                if next == i {
                    break i;
                }
                i = next;
            }
        } else {
            scan(v, local).0
        };
        self.start.set(i);
        self.pose.transform_point3(v[i])
    }
}

/// [`distance`] between the convex hulls of two point sets.
#[cfg(test)]
pub(crate) fn hull_distance(a: &[DVec3], b: &[DVec3]) -> f64 {
    distance(&Points(a), &Points(b))
}

/// A lower bound on the distance (m) between convex shapes `a` and `b`,
/// accurate to about 1e-9 m: GJK on their Minkowski difference. Zero when
/// they touch or overlap.
#[cfg(test)]
pub(crate) fn distance(a: &impl Support, b: &impl Support) -> f64 {
    distance_from(a, b, None).0
}

/// [`distance`], starting from direction `hint` (from `a` towards `b`
/// reversed: the last returned direction) when given; also returns the
/// final direction.
pub(crate) fn distance_from(
    a: &impl Support,
    b: &impl Support,
    hint: Option<DVec3>,
) -> (f64, DVec3) {
    const REL_EPS: f64 = 1e-9;
    let h = hint
        .filter(|h| h.length_squared() > 0.0)
        .unwrap_or(DVec3::X);
    let first = a.support(-h) - b.support(h);
    let mut simplex = Simplex::of(&[first]);
    let mut v = first;
    for _ in 0..64 {
        let vv = v.length_squared();
        if vv <= 1e-24 {
            return (0.0, v);
        }
        // the point of the difference furthest along -v
        let w = a.support(-v) - b.support(v);
        let vw = v.dot(w);
        if vv - vw <= REL_EPS * vv {
            break;
        }
        if simplex.len == 4 {
            // cannot grow (numerical trouble): the bound so far stands
            break;
        }
        simplex.push(w);
        match closest_on_simplex(simplex.as_slice()) {
            None => return (0.0, v),
            Some((p, kept)) => {
                v = p;
                simplex = kept;
            }
        }
    }
    // every point p of the difference has v.p >= v.w for the exact
    // minimizer w: so |p| >= v.w / |v|
    let vv = v.length_squared();
    if vv <= 1e-24 {
        return (0.0, v);
    }
    let w = a.exact_support(-v) - b.exact_support(v);
    ((v.dot(w) / vv.sqrt()).max(0.0), v)
}

/// Up to four points of the Minkowski difference.
#[derive(Clone, Copy)]
struct Simplex {
    points: [DVec3; 4],
    len: usize,
}

impl Simplex {
    fn of(points: &[DVec3]) -> Self {
        let mut s = Self {
            points: [DVec3::ZERO; 4],
            len: points.len(),
        };
        s.points[..points.len()].copy_from_slice(points);
        s
    }

    fn push(&mut self, p: DVec3) {
        self.points[self.len] = p;
        self.len += 1;
    }

    fn as_slice(&self) -> &[DVec3] {
        &self.points[..self.len]
    }
}

/// The point of the simplex closest to the origin and the smallest face of
/// it that contains that point; `None` when the simplex (a tetrahedron)
/// contains the origin.
fn closest_on_simplex(s: &[DVec3]) -> Option<(DVec3, Simplex)> {
    match s.len() {
        1 => Some((s[0], Simplex::of(s))),
        2 => Some(closest_on_segment(s[0], s[1])),
        3 => Some(closest_on_triangle(s[0], s[1], s[2])),
        _ => closest_on_tetrahedron(s[0], s[1], s[2], s[3]),
    }
}

fn closest_on_segment(a: DVec3, b: DVec3) -> (DVec3, Simplex) {
    let ab = b - a;
    let den = ab.length_squared();
    let t = if den > 0.0 { -a.dot(ab) / den } else { 0.0 };
    if t <= 0.0 {
        (a, Simplex::of(&[a]))
    } else if t >= 1.0 {
        (b, Simplex::of(&[b]))
    } else {
        (a + ab * t, Simplex::of(&[a, b]))
    }
}

/// Ericson, Real-Time Collision Detection, 5.1.5, with the point at the
/// origin.
fn closest_on_triangle(a: DVec3, b: DVec3, c: DVec3) -> (DVec3, Simplex) {
    let (ab, ac, ap) = (b - a, c - a, -a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, Simplex::of(&[a]));
    }
    let bp = -b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (b, Simplex::of(&[b]));
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let t = d1 / (d1 - d3);
        return (a + ab * t, Simplex::of(&[a, b]));
    }
    let cp = -c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (c, Simplex::of(&[c]));
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let t = d2 / (d2 - d6);
        return (a + ac * t, Simplex::of(&[a, c]));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * t, Simplex::of(&[b, c]));
    }
    let den = va + vb + vc;
    if den.abs() <= f64::MIN_POSITIVE {
        // degenerate (collinear) triangle: its longest edge
        let candidates = [
            closest_on_segment(a, b),
            closest_on_segment(b, c),
            closest_on_segment(a, c),
        ];
        return candidates
            .into_iter()
            .min_by(|x, y| x.0.length_squared().total_cmp(&y.0.length_squared()))
            .unwrap_or((a, Simplex::of(&[a])));
    }
    let (v, w) = (vb / den, vc / den);
    (a + ab * v + ac * w, Simplex::of(&[a, b, c]))
}

fn closest_on_tetrahedron(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> Option<(DVec3, Simplex)> {
    // origin outside the face (p, q, r), whose opposite vertex is s
    let outside = |p: DVec3, q: DVec3, r: DVec3, s: DVec3| {
        let n = (q - p).cross(r - p);
        let sp = (s - p).dot(n);
        let op = (-p).dot(n);
        // a flat tetrahedron has no inside: test every face
        sp.abs() <= 1e-18 || op * sp < 0.0
    };
    let mut best: Option<(DVec3, Simplex)> = None;
    for (p, q, r, s) in [(a, b, c, d), (a, c, d, b), (a, d, b, c), (b, d, c, a)] {
        if outside(p, q, r, s) {
            let cand = closest_on_triangle(p, q, r);
            if best
                .as_ref()
                .is_none_or(|b| cand.0.length_squared() < b.0.length_squared())
            {
                best = Some(cand);
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clustered_support_is_the_scanned_one() {
        // points on and in a squashed sphere, from every start
        let mut rng = SplitMix64::new(9);
        let v: Vec<DVec3> = (0..700)
            .map(|k| {
                let p = DVec3::new(
                    rng.uniform(-1.0, 1.0),
                    rng.uniform(-1.0, 1.0),
                    rng.uniform(-1.0, 1.0),
                );
                let p = if k % 3 == 0 { p } else { p.normalize() };
                p * DVec3::new(0.3, 0.1, 0.05) + DVec3::new(0.2, -0.1, 0.4)
            })
            .collect();
        let hull = ConvexHull::new(1, "l", v.clone(), &[]);
        for k in 0..3000 {
            let d = DVec3::new(
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
            );
            let i = hull.exact_support_index(d, k % v.len());
            assert_eq!(v[i].dot(d), scan(&v, d).1.dot(d), "{d}");
        }
    }
    use robot_foresight::SplitMix64;

    fn cube(c: DVec3, h: f64) -> Vec<DVec3> {
        (0..8)
            .map(|k| {
                c + DVec3::new(
                    if k & 1 == 0 { -h } else { h },
                    if k & 2 == 0 { -h } else { h },
                    if k & 4 == 0 { -h } else { h },
                )
            })
            .collect()
    }

    #[test]
    fn cube_distances() {
        let a = cube(DVec3::ZERO, 0.5);
        let d = hull_distance(&a, &cube(DVec3::new(2.0, 0.0, 0.0), 0.5));
        assert!((d - 1.0).abs() < 1e-9, "{d}");
        let d = hull_distance(&a, &cube(DVec3::new(2.0, 2.0, 0.0), 0.5));
        assert!((d - 2f64.sqrt()).abs() < 1e-9, "{d}");
        assert_eq!(
            hull_distance(&a, &cube(DVec3::new(0.9, 0.3, 0.2), 0.5)),
            0.0
        );
        assert_eq!(hull_distance(&a, &cube(DVec3::ZERO, 0.1)), 0.0);
    }

    /// Brackets GJK between two bounds on the true distance of random
    /// hulls: an upper bound from sampled points of both hulls, and a lower
    /// bound from separating directions (the best of them is the distance).
    #[test]
    fn between_separating_axis_and_sampled_bounds() {
        let mut rng = SplitMix64::new(3);
        for _ in 0..200 {
            let cloud = |rng: &mut SplitMix64, c: DVec3| -> Vec<DVec3> {
                (0..12)
                    .map(|_| {
                        c + DVec3::new(
                            rng.uniform(-0.3, 0.3),
                            rng.uniform(-0.3, 0.3),
                            rng.uniform(-0.3, 0.3),
                        )
                    })
                    .collect()
            };
            let a = cloud(&mut rng, DVec3::ZERO);
            let off = DVec3::new(
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
            );
            let b = cloud(&mut rng, off);
            let d = hull_distance(&a, &b);
            // sampled points of both hulls (vertices, edges' points)
            let mut sampled = f64::INFINITY;
            for &p in &a {
                for &q in &b {
                    sampled = sampled.min(p.distance(q));
                }
            }
            for _ in 0..4000 {
                let mix = |pts: &[DVec3], rng: &mut SplitMix64| {
                    let (i, j, k) = (
                        (rng.uniform(0.0, 1.0) * 12.0) as usize % 12,
                        (rng.uniform(0.0, 1.0) * 12.0) as usize % 12,
                        (rng.uniform(0.0, 1.0) * 12.0) as usize % 12,
                    );
                    let (u, v) = (rng.uniform(0.0, 1.0), rng.uniform(0.0, 1.0));
                    let (u, v) = if u + v > 1.0 {
                        (1.0 - u, 1.0 - v)
                    } else {
                        (u, v)
                    };
                    pts[i] + (pts[j] - pts[i]) * u + (pts[k] - pts[i]) * v
                };
                sampled = sampled.min(mix(&a, &mut rng).distance(mix(&b, &mut rng)));
            }
            assert!(d <= sampled + 1e-9, "{d} > {sampled}");
            let sep = |dir: DVec3| {
                let min_a = a.iter().map(|p| p.dot(dir)).fold(f64::INFINITY, f64::min);
                let max_b = b
                    .iter()
                    .map(|p| p.dot(dir))
                    .fold(f64::NEG_INFINITY, f64::max);
                min_a - max_b
            };
            let random_dir = |rng: &mut SplitMix64, scale: f64| {
                DVec3::new(
                    rng.uniform(-scale, scale),
                    rng.uniform(-scale, scale),
                    rng.uniform(-scale, scale),
                )
            };
            // random directions, then a shrinking local search
            let mut dir = DVec3::X;
            for _ in 0..2000 {
                let cand = random_dir(&mut rng, 1.0).normalize();
                if sep(cand) > sep(dir) {
                    dir = cand;
                }
            }
            for scale in [0.1, 0.03, 0.01, 3e-3, 1e-3, 3e-4, 1e-4, 3e-5, 1e-5] {
                for _ in 0..300 {
                    let cand = (dir + random_dir(&mut rng, scale)).normalize();
                    if sep(cand) > sep(dir) {
                        dir = cand;
                    }
                }
            }
            let separation = sep(dir).max(0.0);
            // GJK's bound is at least as good as any sampled direction, and
            // the best searched direction comes within 0.1 mm of the distance
            assert!(d >= separation - 1e-7, "{d} < {separation}");
            assert!(d <= separation + 1e-4, "{d} > {separation}");
        }
    }

    #[test]
    fn parses_and_rejects() {
        let h = parse_hulls("# c\nhull a\n0 0 0\n1 0 0\n0 1 0\n0 0 1 # tip\n").unwrap();
        assert_eq!(h.len(), 1);
        assert_eq!(h[0].1.len(), 4);
        assert!(parse_hulls("0 0 0\n").is_err());
        assert!(parse_hulls("hull a\n0 0\n").is_err());
        assert!(parse_hulls("hull a\n0 0 0\n").is_err());
        let h = parse_hulls("hull a\n0 0 0\n1 0 0\n0 1 0\n0 0 1\nf 0 1 2\n").unwrap();
        assert_eq!(h[0].2, vec![[0, 1, 2]]);
        assert!(parse_hulls("hull a\n0 0 0\n1 0 0\n0 1 0\n0 0 1\nf 0 1 4\n").is_err());
    }

    /// Walking the surface finds the furthest vertex, and the distance
    /// between placed hulls is that between their placed vertices.
    #[test]
    fn surface_walk_supports_match_scans() {
        let arm = crate::tuning::panda();
        let mut rng = SplitMix64::new(5);
        let rand = |rng: &mut SplitMix64| {
            DVec3::new(
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
            )
        };
        for h in &arm.hulls {
            assert_eq!(h.neighbors.len(), h.vertices_m.len());
            let pose = DAffine3::from_rotation_translation(
                glam::DQuat::from_scaled_axis(rand(&mut rng) * 2.0),
                rand(&mut rng),
            );
            let placed = PlacedHull::new(h, pose);
            let points: Vec<DVec3> = h
                .vertices_m
                .iter()
                .map(|v| pose.transform_point3(*v))
                .collect();
            for _ in 0..500 {
                let d = rand(&mut rng);
                let walked = placed.support(d).dot(d);
                let scanned = scan(&points, d).1.dot(d);
                assert!((walked - scanned).abs() < 1e-12, "{walked} {scanned}");
            }
            let other = cube(rand(&mut rng) * 0.5, 0.05);
            let a = distance(&placed, &Points(&other));
            let b = hull_distance(&points, &other);
            assert!((a - b).abs() < 1e-9, "{a} {b}");
        }
    }
}
