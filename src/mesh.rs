//! Collision meshes: STL and OBJ triangles, an approximate convex
//! decomposition into hulls, and a capsule around each.

use glam::DVec3;

/// The vertices of a mesh file: binary or ASCII STL, or OBJ (`v` lines),
/// told apart by content. Units as written (URDF meshes are in metres
/// unless the `<mesh scale>` says otherwise).
///
/// # Errors
///
/// A message when the bytes are none of these, or hold no vertex.
pub(crate) fn mesh_vertices(bytes: &[u8]) -> Result<Vec<DVec3>, String> {
    let v = if is_binary_stl(bytes) {
        binary_stl(bytes)
    } else {
        let text = std::str::from_utf8(bytes).map_err(|_| "not STL or OBJ".to_string())?;
        if text.trim_start().starts_with("solid") {
            ascii_lines(text, "vertex")?
        } else {
            ascii_lines(text, "v")?
        }
    };
    if v.is_empty() {
        return Err("no vertices".into());
    }
    Ok(v)
}

/// The triangles of a mesh file (see [`mesh_vertices`]): STL facets, or
/// OBJ `f` polygons fanned into triangles. Empty for an OBJ of points
/// alone.
///
/// # Errors
///
/// As [`mesh_vertices`].
pub(crate) fn mesh_triangles(bytes: &[u8]) -> Result<Vec<[DVec3; 3]>, String> {
    let text = (!is_binary_stl(bytes))
        .then(|| std::str::from_utf8(bytes).ok())
        .flatten();
    let obj = text.filter(|t| !t.trim_start().starts_with("solid"));
    let Some(obj) = obj else {
        let v = mesh_vertices(bytes)?;
        return Ok(v.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect());
    };
    let v = mesh_vertices(bytes)?;
    let mut out = Vec::new();
    for line in obj.lines() {
        let mut w = line.split_whitespace();
        if w.next() != Some("f") {
            continue;
        }
        // `i`, `i/t`, `i//n` or `i/t/n`; negative indices count from the end
        let idx: Vec<usize> = w
            .map(|t| {
                let i: i64 = t
                    .split('/')
                    .next()
                    .and_then(|x| x.parse().ok())
                    .ok_or_else(|| format!("bad face in `{line}`"))?;
                let k = if i < 0 { v.len() as i64 + i } else { i - 1 };
                usize::try_from(k)
                    .ok()
                    .filter(|&k| k < v.len())
                    .ok_or_else(|| format!("face index out of range in `{line}`"))
            })
            .collect::<Result<_, _>>()?;
        for k in 1..idx.len().saturating_sub(1) {
            out.push([v[idx[0]], v[idx[k]], v[idx[k + 1]]]);
        }
    }
    Ok(out)
}

fn is_binary_stl(b: &[u8]) -> bool {
    b.len() >= 84 && {
        let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
        n.checked_mul(50).and_then(|x| x.checked_add(84)) == Some(b.len())
    }
}

fn binary_stl(b: &[u8]) -> Vec<DVec3> {
    let f = |o: usize| f64::from(f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]));
    let n = (b.len() - 84) / 50;
    let mut out = Vec::with_capacity(3 * n);
    for t in 0..n {
        let o = 84 + 50 * t + 12;
        for k in 0..3 {
            let p = o + 12 * k;
            out.push(DVec3::new(f(p), f(p + 4), f(p + 8)));
        }
    }
    out
}

/// The points of lines starting with `key` and three numbers.
fn ascii_lines(text: &str, key: &str) -> Result<Vec<DVec3>, String> {
    let mut out = Vec::new();
    for line in text.lines() {
        let mut w = line.split_whitespace();
        if w.next() != Some(key) {
            continue;
        }
        let n: Vec<f64> = w
            .take(3)
            .map(|x| x.parse().map_err(|_| format!("bad number in `{line}`")))
            .collect::<Result<_, _>>()?;
        if n.len() != 3 {
            return Err(format!("expected three numbers in `{line}`"));
        }
        out.push(DVec3::new(n[0], n[1], n[2]));
    }
    Ok(out)
}

/// The convex hull of `points`: its vertices and the triangles of its
/// surface (indices into them, counter-clockwise seen from outside). Flat
/// or degenerate point sets give their distinct points and no triangles.
pub(crate) fn convex_hull(points: &[DVec3]) -> (Vec<DVec3>, Vec<[usize; 3]>) {
    // distinct points, farthest from the centre first: the hull grows
    // quickly and most later points are inside it
    let mut pts: Vec<DVec3> = points.to_vec();
    pts.sort_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(a.z.total_cmp(&b.z))
    });
    pts.dedup_by(|a, b| a.distance_squared(*b) < 1e-18);
    let n = pts.len();
    if n < 4 {
        return (pts, Vec::new());
    }
    let centre = pts.iter().copied().sum::<DVec3>() / n as f64;
    pts.sort_by(|a, b| {
        b.distance_squared(centre)
            .total_cmp(&a.distance_squared(centre))
    });
    let scale = pts[0].distance(centre).max(1e-9);
    // CAD meshes (and subdivided triangles) put many points exactly on
    // lines and planes, where rounding makes the faces a point sees no
    // longer one patch. The hull is built on the points each moved by up
    // to 1e-7 of the part's size (10 nm for a 10 cm link) in a fixed
    // pseudo-random direction, which leaves no such ties, and returned
    // with the points as they were: within that of containing them.
    let original = pts.clone();
    let mut state = 0x9e37_79b9_7f4a_7c15_u64;
    let mut jitter = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (state >> 11) as f64 / (1u64 << 53) as f64 - 0.5
    };
    for p in &mut pts {
        *p += DVec3::new(jitter(), jitter(), jitter()) * (2e-7 * scale);
    }
    // a point less than this outside counts as on the surface, so the
    // many points of a flat CAD face are not kept as vertices (under the
    // micron a hull check allows for rounding, for parts up to a metre)
    let eps = 1e-6 * scale;

    let Some([i0, i1, i2, i3]) = first_tetrahedron(&pts, 1e-6 * scale) else {
        return (pts, Vec::new());
    };
    let inside = (pts[i0] + pts[i1] + pts[i2] + pts[i3]) / 4.0;
    let plane = |f: &[usize; 3]| -> (DVec3, f64) {
        let nrm = (pts[f[1]] - pts[f[0]])
            .cross(pts[f[2]] - pts[f[0]])
            .normalize_or_zero();
        (nrm, nrm.dot(pts[f[0]]))
    };
    let outward = |f: [usize; 3]| -> [usize; 3] {
        let (nrm, d) = plane(&f);
        if nrm.dot(inside) > d {
            [f[0], f[2], f[1]]
        } else {
            f
        }
    };
    // faces kept in a slab (removed ones become None) with a map from
    // each directed edge to its face, so the region a point sees is grown
    // across neighbours: a connected patch, as on an exact hull
    type Face = ([usize; 3], DVec3, f64);
    let mut faces: Vec<Option<Face>> = Vec::new();
    let mut edge_face: std::collections::HashMap<(usize, usize), usize> =
        std::collections::HashMap::new();
    let add = |faces: &mut Vec<Option<Face>>,
               edge_face: &mut std::collections::HashMap<(usize, usize), usize>,
               f: [usize; 3]| {
        let (nrm, d) = plane(&f);
        let k = faces.len();
        faces.push(Some((f, nrm, d)));
        for e in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
            edge_face.insert(e, k);
        }
    };
    for f in [[i0, i1, i2], [i0, i1, i3], [i0, i2, i3], [i1, i2, i3]] {
        add(&mut faces, &mut edge_face, outward(f));
    }

    let mut region: Vec<usize> = Vec::new();
    let mut in_region = std::collections::HashSet::new();
    let mut horizon: Vec<(usize, usize)> = Vec::new();
    for (p, &x) in pts.iter().enumerate() {
        if [i0, i1, i2, i3].contains(&p) {
            continue;
        }
        let height = |f: &Face| f.1.dot(x) - f.2;
        // the face it is farthest above, if any is above by more than eps
        let Some(seed) = (0..faces.len())
            .filter_map(|k| faces[k].as_ref().map(|f| (k, height(f))))
            .filter(|&(_, h)| h > eps)
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(k, _)| k)
        else {
            continue;
        };
        // grow across edges to every face the point is above: on an exact
        // hull the faces a point sees form one patch, bounded by a single
        // loop of edges (taking in faces it is a hair below breaks that)
        region.clear();
        in_region.clear();
        region.push(seed);
        in_region.insert(seed);
        let mut at = 0;
        while at < region.len() {
            let f = faces[region[at]].expect("live").0;
            at += 1;
            for (a, b) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
                if let Some(&m) = edge_face.get(&(b, a)) {
                    if !in_region.contains(&m) && height(faces[m].as_ref().expect("live")) > 0.0 {
                        in_region.insert(m);
                        region.push(m);
                    }
                }
            }
        }
        horizon.clear();
        for &k in &region {
            let f = faces[k].expect("live").0;
            for (a, b) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
                let other = edge_face.get(&(b, a)).copied();
                if other.is_none_or(|m| !in_region.contains(&m)) {
                    horizon.push((a, b));
                }
            }
        }
        for &k in &region {
            let f = faces[k].take().expect("live").0;
            for e in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
                if edge_face.get(&e) == Some(&k) {
                    edge_face.remove(&e);
                }
            }
        }
        for &(a, b) in &horizon {
            add(&mut faces, &mut edge_face, [a, b, p]);
        }
    }
    let faces: Vec<Face> = faces.into_iter().flatten().collect();
    // keep only the points the surface uses
    let mut index = vec![usize::MAX; n];
    let mut verts = Vec::new();
    let tris = faces
        .iter()
        .map(|(f, ..)| {
            f.map(|i| {
                if index[i] == usize::MAX {
                    index[i] = verts.len();
                    verts.push(original[i]);
                }
                index[i]
            })
        })
        .collect();
    (verts, tris)
}

/// Four well-spread points of `pts` (the first, the farthest from it, the
/// farthest from their line, the farthest from their plane), or `None`
/// when the points are flat to within `eps`.
fn first_tetrahedron(pts: &[DVec3], eps: f64) -> Option<[usize; 4]> {
    let n = pts.len();
    let farthest = |f: &dyn Fn(DVec3) -> f64| {
        (0..n)
            .max_by(|&a, &b| f(pts[a]).total_cmp(&f(pts[b])))
            .unwrap_or(0)
    };
    let i0 = 0;
    let i1 = farthest(&|p| p.distance_squared(pts[i0]));
    let line = (pts[i1] - pts[i0]).normalize_or_zero();
    let off_line = |p: DVec3| {
        let d = p - pts[i0];
        (d - line * d.dot(line)).length()
    };
    let i2 = farthest(&off_line);
    let normal = (pts[i1] - pts[i0])
        .cross(pts[i2] - pts[i0])
        .normalize_or_zero();
    let off_plane = |p: DVec3| (p - pts[i0]).dot(normal).abs();
    let i3 = farthest(&off_plane);
    (off_line(pts[i2]) > 10.0 * eps && off_plane(pts[i3]) > 10.0 * eps).then_some([i0, i1, i2, i3])
}

/// Up to this many distinct points the exact hull is taken, and kept if
/// it has at most this many vertices ([`bounding_hull`]).
const EXACT_UP_TO: usize = 5000;
const EXACT_VERTICES: usize = 1000;
/// Directions of the supporting planes of a bounded hull (and the six
/// axis directions besides).
const DIRECTIONS: usize = 150;

/// A convex hull containing every point, with few vertices: the exact hull
/// when it is small (see [`EXACT_UP_TO`]); otherwise (CAD meshes, tens of
/// thousands of vertices) the polytope bounded by the supporting planes of
/// the points in [`DIRECTIONS`] directions spread over the sphere and the
/// six axis directions (CAD parts are mostly square to their axes). It
/// contains every point by construction and stands off the exact hull
/// only at its corners, by about 1% of the part's size.
pub(crate) fn bounding_hull(points: &[DVec3]) -> (Vec<DVec3>, Vec<[usize; 3]>) {
    let mut distinct = points.to_vec();
    distinct.sort_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(a.z.total_cmp(&b.z))
    });
    distinct.dedup();
    if distinct.len() <= EXACT_UP_TO {
        let (v, f) = convex_hull(&distinct);
        if v.len() <= EXACT_VERTICES {
            return (v, f);
        }
    }
    let c = distinct.iter().copied().sum::<DVec3>() / distinct.len() as f64;
    let (lo, hi) = distinct.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(a, b), p| (a.min(*p), b.max(*p)),
    );
    let half = (0.5 * (hi - lo)).max(DVec3::splat(1e-3 * (hi - lo).max_element()));
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    let dirs = (0..DIRECTIONS)
        .map(|k| {
            let z = 1.0 - 2.0 * (k as f64 + 0.5) / DIRECTIONS as f64;
            let r = (1.0 - z * z).sqrt();
            let a = golden * k as f64;
            // the normals of evenly spread points of the part's box-shaped
            // ellipsoid: more directions where it curves sharply
            (DVec3::new(r * a.cos(), r * a.sin(), z) / half).normalize()
        })
        .chain([
            DVec3::X,
            DVec3::NEG_X,
            DVec3::Y,
            DVec3::NEG_Y,
            DVec3::Z,
            DVec3::NEG_Z,
        ]);
    // each plane n.(x - c) = h as the dual point n / h; the dual hull's
    // faces m.y = 1 are the polytope's vertices c + m
    let mut dual = Vec::new();
    for n in dirs {
        let h = distinct
            .iter()
            .map(|p| n.dot(*p - c))
            .fold(f64::MIN, f64::max);
        if h <= 1e-12 {
            return convex_hull(&distinct); // flat: no polytope to bound with
        }
        dual.push(n / h);
    }
    let (dv, df) = convex_hull(&dual);
    let corners: Vec<DVec3> = df
        .iter()
        .filter_map(|t| {
            let nrm = (dv[t[1]] - dv[t[0]]).cross(dv[t[2]] - dv[t[0]]);
            let k = nrm.dot(dv[t[0]]);
            (k > 1e-12).then(|| c + nrm / k)
        })
        .collect();
    convex_hull(&corners)
}

/// How far (m) a piece's hull may stand off its surface before the piece
/// is split, and the most times a mesh is halved (at most `2^depth`
/// pieces).
const GAP_M: f64 = 0.005;
const MAX_DEPTH: u32 = 4;
/// Triangles sampled to judge a piece, and points to take its hull.
const SAMPLE_TRIANGLES: usize = 800;
const SAMPLE_POINTS: usize = 1500;
/// A halving is kept only if the halves' hulls together hold at most this
/// share of the whole's volume.
const SAVES: f64 = 0.85;

/// Convex pieces covering a mesh's surface, each a hull containing its
/// triangles ([`bounding_hull`]): an approximate convex decomposition. A
/// piece whose hull stands off its surface by more than [`GAP_M`] (a
/// concave part: a bracket, a C-shaped jaw) is halved by a plane across
/// one of its three axes, the one whose halves have the least hull volume
/// together, if that saves enough volume ([`SAVES`]), at most
/// [`MAX_DEPTH`] times. Convex meshes stay one hull. The union covers the
/// surface; a link's solid is reached through its surface, so a motion
/// from a clear start meets a piece before anything deeper.
pub(crate) fn convex_pieces(tris: &[[DVec3; 3]]) -> Vec<(Vec<DVec3>, Vec<[usize; 3]>)> {
    let mut out = Vec::new();
    split(fine(tris), 0, &mut out);
    if out.len() == 1 {
        // not split: the hull of the mesh's own vertices (the midpoints
        // of the subdivision lie on its edges and would only add vertices)
        let points: Vec<DVec3> = tris.iter().flatten().copied().collect();
        out[0] = bounding_hull(&points);
    }
    out
}

/// `tris` with every edge longer than 1/16 of the mesh's size halved
/// (up to 30 000 triangles), so a halving plane parts triangles cleanly.
fn fine(tris: &[[DVec3; 3]]) -> Vec<[DVec3; 3]> {
    let (lo, hi) = tris.iter().flatten().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(a, b), p| (a.min(*p), b.max(*p)),
    );
    let longest = (hi - lo).length() / 16.0;
    let mut out = Vec::with_capacity(tris.len());
    let mut todo: Vec<[DVec3; 3]> = tris.to_vec();
    while let Some(t) = todo.pop() {
        let e = [0, 1, 2].map(|k| t[k].distance(t[(k + 1) % 3]));
        let k = (0..3).max_by(|&a, &b| e[a].total_cmp(&e[b])).unwrap_or(0);
        if e[k] <= longest || out.len() + todo.len() > 30_000 {
            out.push(t);
            continue;
        }
        let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
        let m = 0.5 * (a + b);
        todo.push([a, m, c]);
        todo.push([m, b, c]);
    }
    out
}

fn split(tris: Vec<[DVec3; 3]>, depth: u32, out: &mut Vec<(Vec<DVec3>, Vec<[usize; 3]>)>) {
    let points: Vec<DVec3> = tris.iter().flatten().copied().collect();
    let keep = |out: &mut Vec<_>| out.push(bounding_hull(&points));
    if depth >= MAX_DEPTH || tris.len() < 8 {
        return keep(out);
    }
    let (hv, hf) = convex_hull(&sampled(&points, SAMPLE_POINTS));
    if hf.is_empty() || hull_gap(&hv, &hf, &tris) <= GAP_M {
        return keep(out);
    }
    let whole = hull_volume(&hv, &hf);
    // halve across the axis that leaves the least hull volume
    let centre = |t: &[DVec3; 3]| (t[0] + t[1] + t[2]) / 3.0;
    let (lo, hi) = tris.iter().map(centre).fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(a, b), c| (a.min(c), b.max(c)),
    );
    let mid = 0.5 * (lo + hi);
    let best = (0..3)
        .filter_map(|axis| {
            let (a, b): (Vec<_>, Vec<_>) = tris.iter().partition(|t| centre(t)[axis] < mid[axis]);
            if a.is_empty() || b.is_empty() {
                return None;
            }
            let vol = |side: &[[DVec3; 3]]| {
                let pts: Vec<DVec3> = side.iter().flatten().copied().collect();
                let (v, f) = convex_hull(&sampled(&pts, SAMPLE_POINTS));
                hull_volume(&v, &f)
            };
            Some((vol(&a) + vol(&b), a, b))
        })
        .min_by(|x, y| x.0.total_cmp(&y.0));
    match best {
        Some((v, a, b)) if v < SAVES * whole => {
            split(a, depth + 1, out);
            split(b, depth + 1, out);
        }
        _ => keep(out),
    }
}

/// At most about `n` of `items`, evenly strided.
fn sampled<T: Copy>(items: &[T], n: usize) -> Vec<T> {
    let step = items.len().div_ceil(n.max(1)).max(1);
    items.iter().step_by(step).copied().collect()
}

/// Volume of a closed hull.
fn hull_volume(v: &[DVec3], f: &[[usize; 3]]) -> f64 {
    if f.is_empty() {
        return 0.0;
    }
    let c = v.iter().copied().sum::<DVec3>() / v.len() as f64;
    f.iter()
        .map(|t| (v[t[0]] - c).dot((v[t[1]] - c).cross(v[t[2]] - c)) / 6.0)
        .sum::<f64>()
        .abs()
}

/// How far (m) the hull stands off the surface at most: the largest
/// distance from its vertices and face centres to the nearest triangle
/// (of a sample, which can only make it larger).
fn hull_gap(v: &[DVec3], f: &[[usize; 3]], tris: &[[DVec3; 3]]) -> f64 {
    let tris = sampled(tris, SAMPLE_TRIANGLES);
    let probes = v
        .iter()
        .copied()
        .chain(f.iter().map(|t| (v[t[0]] + v[t[1]] + v[t[2]]) / 3.0));
    probes
        .map(|p| {
            tris.iter()
                .map(|t| point_triangle_distance(p, t))
                .fold(f64::INFINITY, f64::min)
        })
        .fold(0.0, f64::max)
}

/// Distance from `p` to triangle `t`.
fn point_triangle_distance(p: DVec3, t: &[DVec3; 3]) -> f64 {
    let (a, b, c) = (t[0], t[1], t[2]);
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length();
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return p.distance(a + ab * (d1 / (d1 - d3)));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return p.distance(a + ac * (d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return p.distance(b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let denom = 1.0 / (va + vb + vc);
    p.distance(a + ab * (vb * denom) + ac * (vc * denom))
}

/// A capsule containing every point: its axis ends and radius. The axis is
/// the points' principal direction through their centroid, the radius
/// their largest distance from that line, and the ends as close together
/// as that radius allows.
pub(crate) fn enclosing_capsule(points: &[DVec3]) -> (DVec3, DVec3, f64) {
    let n = points.len().max(1) as f64;
    let c = points.iter().copied().sum::<DVec3>() / n;
    // principal direction by power iteration on the covariance
    let cov = points.iter().fold([[0.0; 3]; 3], |mut m, p| {
        let d = (*p - c).to_array();
        for (i, row) in m.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x += d[i] * d[j];
            }
        }
        m
    });
    let mut axis = DVec3::new(1.0, 0.7, 0.3).normalize();
    for _ in 0..64 {
        let a = axis.to_array();
        let next = DVec3::from_array(std::array::from_fn(|i| {
            (0..3).map(|j| cov[i][j] * a[j]).sum::<f64>()
        }));
        if next.length() < 1e-15 {
            break;
        }
        axis = next.normalize();
    }
    let (along, off): (Vec<f64>, Vec<f64>) = points
        .iter()
        .map(|p| {
            let d = *p - c;
            let t = d.dot(axis);
            (t, (d - axis * t).length())
        })
        .unzip();
    let r = off.iter().copied().fold(0.0, f64::max);
    // each point is within r of the segment once the segment reaches to
    // within sqrt(r^2 - off^2) of it along the axis
    let reach = |k: usize| (r * r - off[k] * off[k]).max(0.0).sqrt();
    let lo = (0..points.len())
        .map(|k| along[k] + reach(k))
        .fold(f64::INFINITY, f64::min);
    let hi = (0..points.len())
        .map(|k| along[k] - reach(k))
        .fold(f64::NEG_INFINITY, f64::max);
    if lo >= hi {
        // a sphere does: centred where the two bounds meet, grown to fit
        let m = c + axis * (0.5 * (lo + hi));
        let r = points.iter().map(|p| p.distance(m)).fold(0.0, f64::max);
        return (m, m, r);
    }
    (c + axis * lo, c + axis * hi, r)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube() -> Vec<DVec3> {
        let mut v = Vec::new();
        for x in [-1.0, 1.0] {
            for y in [-1.0, 1.0] {
                for z in [-1.0, 1.0] {
                    v.push(DVec3::new(x, y, z));
                }
            }
        }
        v
    }

    #[test]
    fn the_hull_of_a_cube_and_points_inside_it() {
        let mut pts = cube();
        let mut s = 1u64;
        for _ in 0..500 {
            let mut r = || {
                s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                (s >> 11) as f64 / (1u64 << 53) as f64 * 1.8 - 0.9
            };
            pts.push(DVec3::new(r(), r(), r()));
        }
        let (v, f) = convex_hull(&pts);
        assert_eq!(v.len(), 8);
        assert_eq!(f.len(), 12);
        // closed and outward: every edge in two faces, once each way, and
        // every vertex behind every face
        for t in &f {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let twins = f
                    .iter()
                    .filter(|g| [(g[0], g[1]), (g[1], g[2]), (g[2], g[0])].contains(&(b, a)))
                    .count();
                assert_eq!(twins, 1);
            }
            let n = (v[t[1]] - v[t[0]]).cross(v[t[2]] - v[t[0]]);
            assert!(v.iter().all(|p| n.dot(*p - v[t[0]]) <= 1e-9));
        }
    }

    #[test]
    fn the_capsule_contains_the_points() {
        let pts: Vec<DVec3> = cube()
            .into_iter()
            .map(|p| p * DVec3::new(0.05, 0.05, 0.3) + DVec3::new(0.1, 0.0, 0.2))
            .collect();
        let (a, b, r) = enclosing_capsule(&pts);
        assert!((r - 0.05 * 2f64.sqrt()).abs() < 1e-9, "{r}");
        let seg = |p: DVec3| {
            let t = ((p - a).dot(b - a) / (b - a).length_squared()).clamp(0.0, 1.0);
            p.distance(a + (b - a) * t)
        };
        assert!(pts.iter().all(|p| seg(*p) <= r + 1e-9));
        assert!(a.distance(b) < 0.6);
    }

    #[test]
    fn a_bounded_hull_contains_every_point() {
        // a dense ellipsoid: too many points for the exact hull
        let mut s = 3u64;
        let mut r = || {
            s = s
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        let pts: Vec<DVec3> = (0..20_000)
            .map(|_| DVec3::new(r(), r(), r()).normalize() * DVec3::new(0.3, 0.05, 0.05))
            .collect();
        let (v, f) = bounding_hull(&pts);
        assert!(v.len() <= 2 * (DIRECTIONS + 6), "{}", v.len());
        for t in &f {
            let n = (v[t[1]] - v[t[0]]).cross(v[t[2]] - v[t[0]]);
            assert!(pts.iter().all(|p| n.dot(*p - v[t[0]]) <= 1e-12));
        }
        // close: no corner more than 4 mm past the 30 x 5 x 5 cm ellipsoid
        let past = v
            .iter()
            .map(|p| ((*p / DVec3::new(0.3, 0.05, 0.05)).length() - 1.0) * 0.05)
            .fold(0.0, f64::max);
        assert!(past < 0.004, "{past}");
    }

    /// The surface of the box `lo`..`hi`, as twelve triangles.
    fn box_tris(lo: DVec3, hi: DVec3) -> Vec<[DVec3; 3]> {
        let p = |i: usize| {
            DVec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            )
        };
        let quads = [
            [0, 1, 3, 2],
            [4, 6, 7, 5],
            [0, 4, 5, 1],
            [2, 3, 7, 6],
            [0, 2, 6, 4],
            [1, 5, 7, 3],
        ];
        quads
            .iter()
            .flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]])
            .collect()
    }

    #[test]
    fn a_hull_of_points_on_lines_and_planes_is_whole() {
        // a surface subdivided: thousands of points on its edges and
        // faces, where rounding once folded the hull
        // a link-like capsule: a 20 cm tube with domed ends, 6 cm across,
        // tilted and rounded to the single precision an STL stores
        let (rings, sides, r) = (24, 32, 0.03);
        let turn = glam::DQuat::from_euler(glam::EulerRot::XYZ, 0.3, -0.7, 1.1);
        let at = |i: usize, k: usize| {
            let t = std::f64::consts::PI * i as f64 / rings as f64;
            let a = std::f64::consts::TAU * k as f64 / sides as f64;
            let z = -r * t.cos() + if i > rings / 2 { 0.2 } else { 0.0 };
            (turn * DVec3::new(r * t.sin() * a.cos(), r * t.sin() * a.sin(), z))
                .as_vec3()
                .as_dvec3()
        };
        let mut skin = Vec::new();
        for i in 0..rings {
            for k in 0..sides {
                let (a, b, c, d) = (at(i, k), at(i, k + 1), at(i + 1, k), at(i + 1, k + 1));
                skin.extend([[a, d, b], [a, c, d]]);
            }
        }
        let tris = fine(&skin);
        let pts: Vec<DVec3> = tris.iter().flatten().copied().collect();
        let (v, f) = convex_hull(&pts);
        assert!(v.len() <= (rings + 1) * sides + 100, "{}", v.len());
        // closed: every edge once each way
        let mut edges = std::collections::HashMap::new();
        for t in &f {
            for e in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *edges.entry(e).or_insert(0) += 1;
            }
        }
        assert!(edges
            .iter()
            .all(|(&(a, b), &n)| n == 1 && edges.get(&(b, a)) == Some(&1)));
        // contains every point, in every direction
        for k in 0..500 {
            let z = 1.0 - 2.0 * (f64::from(k) + 0.5) / 500.0;
            let r = (1.0 - z * z).sqrt();
            let a = 2.399_963 * f64::from(k);
            let d = DVec3::new(r * a.cos(), r * a.sin(), z);
            let hull = v.iter().map(|x| x.dot(d)).fold(f64::MIN, f64::max);
            let all = pts.iter().map(|x| x.dot(d)).fold(f64::MIN, f64::max);
            assert!(all - hull < 1e-7, "{}", all - hull);
        }
        // and its volume is that of the hull of the mesh's own vertices
        let own: Vec<DVec3> = skin.iter().flatten().copied().collect();
        let (ov, of) = convex_hull(&own);
        assert!((hull_volume(&v, &f) / hull_volume(&ov, &of) - 1.0).abs() < 1e-6);
    }

    /// MoveIt's Panda link1, subdivided, is a case that folded the hull
    /// before its points were joggled (it came out 8 times too big); run
    /// where `moveit_resources_panda_description` is installed.
    #[test]
    fn moveit_panda_link1_subdivided_if_installed() {
        let path =
            "/opt/ros/jazzy/share/moveit_resources_panda_description/meshes/collision/link1.stl";
        let Ok(bytes) = std::fs::read(path) else {
            return;
        };
        let raw = mesh_triangles(&bytes).unwrap();
        let own: Vec<DVec3> = raw.iter().flatten().copied().collect();
        let fine_pts: Vec<DVec3> = fine(&raw).iter().flatten().copied().collect();
        let (a, af) = convex_hull(&own);
        let (b, bf) = convex_hull(&fine_pts);
        assert!((hull_volume(&b, &bf) / hull_volume(&a, &af) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn a_box_stays_one_piece_and_an_l_splits() {
        let cube = box_tris(DVec3::ZERO, DVec3::new(0.1, 0.05, 0.3));
        assert_eq!(convex_pieces(&cube).len(), 1);
        // an L of two bars: its hull fills the corner, the pieces do not
        let mut l = box_tris(DVec3::ZERO, DVec3::new(0.3, 0.04, 0.04));
        l.extend(box_tris(DVec3::ZERO, DVec3::new(0.04, 0.04, 0.3)));
        let pieces = convex_pieces(&l);
        assert!(pieces.len() >= 2, "{}", pieces.len());
        let inside = |q: DVec3| {
            pieces.iter().any(|(v, f)| {
                f.iter().all(|t| {
                    let n = (v[t[1]] - v[t[0]]).cross(v[t[2]] - v[t[0]]);
                    n.dot(q - v[t[0]]) <= 1e-12
                })
            })
        };
        // the corner's far point is outside every piece, every triangle
        // corner inside one
        assert!(!inside(DVec3::new(0.2, 0.02, 0.2)));
        assert!(l.iter().flatten().all(|p| inside(*p)));
    }

    #[test]
    fn stl_both_ways_and_obj() {
        let ascii = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid t\n";
        assert_eq!(mesh_vertices(ascii.as_bytes()).unwrap().len(), 3);
        let mut bin = vec![0u8; 80];
        bin.extend(1u32.to_le_bytes());
        bin.extend([0u8; 12]);
        for v in [[0f32, 0., 0.], [1., 0., 0.], [0., 2., 0.]] {
            for x in v {
                bin.extend(x.to_le_bytes());
            }
        }
        bin.extend([0u8; 2]);
        let v = mesh_vertices(&bin).unwrap();
        assert_eq!(v[2], DVec3::new(0.0, 2.0, 0.0));
        let obj = "# a\nv 0 0 0\nv 1 0 0\nvn 0 0 1\nv 0 0 3\nf 1 2 3\n";
        assert_eq!(mesh_vertices(obj.as_bytes()).unwrap()[2].z, 3.0);
        assert!(mesh_vertices(b"<COLLADA/>").is_err());
        let quad = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1/1 2/2 3/3 -1/4\n";
        assert_eq!(mesh_triangles(quad.as_bytes()).unwrap().len(), 2);
        assert_eq!(mesh_triangles(ascii.as_bytes()).unwrap().len(), 1);
    }
}
