//! Collision meshes: STL and OBJ vertices, their convex hull, and a
//! capsule around it.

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
    // CAD meshes put many points on flat faces: a point less than this
    // outside counts as on the surface (well under a micron for a link)
    let eps = 1e-6 * scale;

    let Some([i0, i1, i2, i3]) = first_tetrahedron(&pts, eps) else {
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
        // grow across edges to every face the point is not below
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
                    if !in_region.contains(&m) && height(faces[m].as_ref().expect("live")) > -eps {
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
                    verts.push(pts[i]);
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

/// Above this many distinct points a mesh's hull is bounded instead of
/// computed exactly ([`bounding_hull`]).
const EXACT_UP_TO: usize = 4000;
/// Directions sampled for a bounded hull.
const DIRECTIONS: usize = 400;

/// A convex hull containing every point, with few vertices: the exact hull
/// for small point sets; for large ones (CAD meshes, tens of thousands of
/// vertices) the hull of the extreme points in [`DIRECTIONS`] directions,
/// grown about its centre just enough to contain every point again. Also
/// the factor it was grown by (1 when exact).
pub(crate) fn bounding_hull(points: &[DVec3]) -> (Vec<DVec3>, Vec<[usize; 3]>, f64) {
    let mut distinct = points.to_vec();
    distinct.sort_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(a.z.total_cmp(&b.z))
    });
    distinct.dedup();
    if distinct.len() <= EXACT_UP_TO {
        let (v, f) = convex_hull(&distinct);
        return (v, f, 1.0);
    }
    // extreme points along directions spread over the sphere
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    let mut extreme: Vec<DVec3> = (0..DIRECTIONS)
        .map(|k| {
            let z = 1.0 - 2.0 * (k as f64 + 0.5) / DIRECTIONS as f64;
            let r = (1.0 - z * z).sqrt();
            let a = golden * k as f64;
            let d = DVec3::new(r * a.cos(), r * a.sin(), z);
            distinct
                .iter()
                .copied()
                .max_by(|p, q| p.dot(d).total_cmp(&q.dot(d)))
                .expect("points")
        })
        .collect();
    extreme.sort_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(a.z.total_cmp(&b.z))
    });
    extreme.dedup();
    let (v, f) = convex_hull(&extreme);
    if f.is_empty() {
        return (v, f, 1.0);
    }
    // grow about the centre until every point is inside every face
    let c = v.iter().copied().sum::<DVec3>() / v.len() as f64;
    let planes: Vec<(DVec3, f64)> = f
        .iter()
        .map(|t| {
            let n = (v[t[1]] - v[t[0]])
                .cross(v[t[2]] - v[t[0]])
                .normalize_or_zero();
            (n, n.dot(v[t[0]] - c))
        })
        .filter(|(_, h)| *h > 1e-12)
        .collect();
    // points inside the sphere the planes all clear cannot be outside
    let inner = planes.iter().map(|(_, h)| *h).fold(f64::INFINITY, f64::min);
    let grow = distinct
        .iter()
        .filter(|p| p.distance(c) > inner)
        .map(|p| {
            planes
                .iter()
                .map(|(n, h)| n.dot(*p - c) / h)
                .fold(1.0, f64::max)
        })
        .fold(1.0, f64::max);
    let v = v.into_iter().map(|p| c + (p - c) * grow).collect();
    (v, f, grow)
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
        // a dense sphere: too many points for the exact hull
        let mut s = 3u64;
        let mut r = || {
            s = s
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        let pts: Vec<DVec3> = (0..20_000)
            .map(|_| DVec3::new(r(), r(), r()).normalize() * 0.05)
            .collect();
        let (v, f, grow) = bounding_hull(&pts);
        assert!(
            v.len() <= DIRECTIONS && grow > 1.0 && grow < 1.01,
            "{} {grow}",
            v.len()
        );
        for t in &f {
            let n = (v[t[1]] - v[t[0]]).cross(v[t[2]] - v[t[0]]);
            assert!(pts.iter().all(|p| n.dot(*p - v[t[0]]) <= 1e-12));
        }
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
    }
}
