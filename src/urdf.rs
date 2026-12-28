//! Serial chains from URDF.
//!
//! [`SerialChain::from_urdf`] walks the kinematic tree from a base link to
//! a tip link and keeps that path: revolute, continuous and prismatic
//! joints become [`Joint`]s with [`JointPlacement::Origin`]; fixed joints are
//! folded into the next moving joint's origin, or into the tool offset when
//! they come after the last one.
//!
//! `<collision>` primitives of the links on the path, and of the links
//! beyond the tip (fingers, held at their joints' zero), become
//! [`SerialChain::capsules`]: a cylinder is read as the capsule around its
//! axis (it contains the cylinder), a sphere as a zero-length capsule and a
//! box as the capsule along its longest edge that contains it. Meshes (STL
//! or OBJ) are read by [`SerialChain::from_urdf_with_meshes`] and
//! [`SerialChain::from_urdf_file`]: each becomes convex pieces (one for a
//! convex mesh), each a hull with the capsule around it. Where a mesh is not read (by [`SerialChain::from_urdf`],
//! or a file that cannot be loaded) or the geometry is of another kind, all
//! collision geometry is ignored and the chain keeps the sphere chain of
//! [`SerialChain::link_radius_m`] along the links.

use glam::{DAffine3, DMat3, DVec3};
use roxmltree::{Document, Node};

use crate::{Capsule, Joint, JointKind, JointPlacement, SerialChain};

/// Why a URDF could not be turned into a chain.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum UrdfError {
    /// Not well-formed XML, or no `<robot>` root.
    Xml(String),
    /// A required element or attribute is missing or not a number.
    Malformed(String),
    /// No joint path leads from the base link to the tip link.
    NoPath {
        /// Requested base link.
        base: String,
        /// Requested tip link.
        tip: String,
    },
    /// A joint on the path has a type or feature this crate does not model
    /// (floating, planar, mimic).
    Unsupported {
        /// The joint.
        joint: String,
        /// What is unsupported.
        what: String,
    },
}

impl std::fmt::Display for UrdfError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Xml(e) => write!(f, "URDF is not valid XML: {e}"),
            Self::Malformed(e) => write!(f, "malformed URDF: {e}"),
            Self::NoPath { base, tip } => write!(f, "no joint path from `{base}` to `{tip}`"),
            Self::Unsupported { joint, what } => {
                write!(f, "joint `{joint}`: {what} is not supported")
            }
        }
    }
}

impl std::error::Error for UrdfError {}

/// One `<joint>` as written.
struct UrdfJoint {
    name: String,
    kind: String,
    parent: String,
    child: String,
    origin: DAffine3,
    axis: DVec3,
    limit: Option<(f64, f64, f64)>,
    /// `<safety_controller>`'s soft position limits, where given
    soft: Option<(f64, f64)>,
    mimic: bool,
}

fn numbers(s: &str, n: usize, what: &str) -> Result<Vec<f64>, UrdfError> {
    let v: Result<Vec<f64>, _> = s.split_whitespace().map(str::parse).collect();
    match v {
        Ok(v) if v.len() == n => Ok(v),
        _ => Err(UrdfError::Malformed(format!(
            "{what}: expected {n} numbers, got `{s}`"
        ))),
    }
}

/// URDF `rpy`: fixed-axis roll about x, then pitch about y, then yaw about
/// z, i.e. `R = Rz(yaw) Ry(pitch) Rx(roll)`.
fn rpy(r: f64, p: f64, y: f64) -> DMat3 {
    DMat3::from_rotation_z(y) * DMat3::from_rotation_y(p) * DMat3::from_rotation_x(r)
}

fn child<'a, 'i>(node: Node<'a, 'i>, tag: &str) -> Option<Node<'a, 'i>> {
    node.children().find(|c| c.has_tag_name(tag))
}

/// The `<origin>` child of `node`, identity when absent.
fn parse_origin(node: Node<'_, '_>) -> Result<DAffine3, UrdfError> {
    Ok(match child(node, "origin") {
        None => DAffine3::IDENTITY,
        Some(o) => {
            let xyz = o
                .attribute("xyz")
                .map_or(Ok(vec![0.0; 3]), |s| numbers(s, 3, "origin xyz"))?;
            let r = o
                .attribute("rpy")
                .map_or(Ok(vec![0.0; 3]), |s| numbers(s, 3, "origin rpy"))?;
            DAffine3 {
                matrix3: rpy(r[0], r[1], r[2]),
                translation: DVec3::new(xyz[0], xyz[1], xyz[2]),
            }
        }
    })
}

/// A capsule in a link's frame: axis ends and radius.
type LinkCapsule = (DVec3, DVec3, f64);

/// One `<collision>` of a link, in the link's frame.
enum LinkCollision {
    /// A primitive, as the capsule containing it.
    Capsule(LinkCapsule),
    /// A mesh file, its scale and placement.
    Mesh {
        file: String,
        scale: DVec3,
        origin: DAffine3,
    },
    /// Geometry this crate does not read.
    Other,
}

/// The `<collision>` elements of `link`.
fn link_collisions(link: Node<'_, '_>) -> Result<Vec<LinkCollision>, UrdfError> {
    let name = link.attribute("name").unwrap_or("?");
    let mut out = Vec::new();
    for c in link.children().filter(|n| n.has_tag_name("collision")) {
        let origin = parse_origin(c)?;
        let Some(shape) = child(c, "geometry").and_then(|g| g.children().find(Node::is_element))
        else {
            return Err(UrdfError::Malformed(format!(
                "link `{name}` has a <collision> without <geometry>"
            )));
        };
        let num = |key: &str| -> Result<f64, UrdfError> {
            shape
                .attribute(key)
                .and_then(|v| v.trim().parse().ok())
                .ok_or_else(|| {
                    UrdfError::Malformed(format!(
                        "link `{name}`: <{}> needs a numeric {key}",
                        shape.tag_name().name()
                    ))
                })
        };
        let (half, r) = match shape.tag_name().name() {
            "cylinder" => (DVec3::Z * 0.5 * num("length")?, num("radius")?),
            "sphere" => (DVec3::ZERO, num("radius")?),
            "box" => {
                let size = shape.attribute("size").ok_or_else(|| {
                    UrdfError::Malformed(format!("link `{name}`: <box> needs a size"))
                })?;
                let v = numbers(size, 3, "box size")?;
                let long = (0..3).fold(0, |m, k| if v[k] > v[m] { k } else { m });
                let (p, q) = ((long + 1) % 3, (long + 2) % 3);
                (DVec3::AXES[long] * 0.5 * v[long], 0.5 * v[p].hypot(v[q]))
            }
            "mesh" => {
                let file = shape.attribute("filename").ok_or_else(|| {
                    UrdfError::Malformed(format!("link `{name}`: <mesh> needs a filename"))
                })?;
                let scale = shape
                    .attribute("scale")
                    .map_or(Ok(vec![1.0; 3]), |s| numbers(s, 3, "mesh scale"))?;
                out.push(LinkCollision::Mesh {
                    file: file.to_owned(),
                    scale: DVec3::from_slice(&scale),
                    origin,
                });
                continue;
            }
            _ => {
                out.push(LinkCollision::Other);
                continue;
            }
        };
        out.push(LinkCollision::Capsule((
            origin.transform_point3(-half),
            origin.transform_point3(half),
            r,
        )));
    }
    Ok(out)
}

fn parse_joint(node: Node<'_, '_>) -> Result<UrdfJoint, UrdfError> {
    let name = node
        .attribute("name")
        .ok_or_else(|| UrdfError::Malformed("joint without a name".into()))?
        .to_owned();
    let attr = |tag: &str, key: &str| -> Result<String, UrdfError> {
        child(node, tag)
            .and_then(|c| c.attribute(key))
            .map(str::to_owned)
            .ok_or_else(|| UrdfError::Malformed(format!("joint `{name}` has no <{tag} {key}>")))
    };
    let kind = node
        .attribute("type")
        .ok_or_else(|| UrdfError::Malformed(format!("joint `{name}` has no type")))?
        .to_owned();
    let parent = attr("parent", "link")?;
    let child_link = attr("child", "link")?;
    let origin = parse_origin(node)?;
    let axis = match child(node, "axis").and_then(|a| a.attribute("xyz")) {
        None => DVec3::X,
        Some(s) => {
            let v = numbers(s, 3, "axis xyz")?;
            let a = DVec3::new(v[0], v[1], v[2]);
            if a.length() < 1e-9 && kind == "fixed" {
                // some exporters write `0 0 0` for fixed joints
                DVec3::X
            } else if a.length() < 1e-9 {
                return Err(UrdfError::Malformed(format!(
                    "joint `{name}` has a zero axis"
                )));
            } else {
                a.normalize()
            }
        }
    };
    let limit = match child(node, "limit") {
        None => None,
        Some(l) => {
            let num = |k: &str, default: f64| -> Result<f64, UrdfError> {
                l.attribute(k).map_or(Ok(default), |s| {
                    s.trim().parse().map_err(|_| {
                        UrdfError::Malformed(format!("joint `{name}` limit {k} = `{s}`"))
                    })
                })
            };
            Some((
                num("lower", 0.0)?,
                num("upper", 0.0)?,
                num("velocity", 0.0)?,
            ))
        }
    };
    // MoveIt plans within the soft limits where a joint has them
    let soft = match child(node, "safety_controller") {
        None => None,
        Some(s) => {
            let num = |k: &str| -> Result<Option<f64>, UrdfError> {
                s.attribute(k).map_or(Ok(None), |v| {
                    v.trim().parse().map(Some).map_err(|_| {
                        UrdfError::Malformed(format!(
                            "joint `{name}` safety_controller {k} = `{v}`"
                        ))
                    })
                })
            };
            match (num("soft_lower_limit")?, num("soft_upper_limit")?) {
                (Some(lo), Some(hi)) => Some((lo, hi)),
                _ => None,
            }
        }
    };
    Ok(UrdfJoint {
        name,
        kind,
        parent,
        child: child_link,
        origin,
        axis,
        limit,
        soft,
        mimic: child(node, "mimic").is_some(),
    })
}

impl SerialChain {
    /// The chain of joints from `base_link` to `tip_link` in a URDF. The
    /// base frame is `base_link`'s frame placed at the world origin (set
    /// [`SerialChain::base`] to move it); the tool frame is `tip_link`'s
    /// frame. Continuous joints get limits of `[-pi, pi]`, and a missing or
    /// zero velocity limit becomes 1 (rad/s or m/s). The collision radius
    /// starts at 5 cm.
    ///
    /// # Errors
    ///
    /// [`UrdfError`] when the XML is malformed, no path joins the two
    /// links, or a joint on the path is floating, planar or mimics another.
    pub fn from_urdf(xml: &str, base_link: &str, tip_link: &str) -> Result<Self, UrdfError> {
        Self::parse_urdf(xml, base_link, tip_link).map(|(chain, _)| chain)
    }

    /// [`Self::from_urdf`], also reading `<mesh>` collision geometry (STL or
    /// OBJ) through `load`, which turns a file name as the URDF writes it
    /// into the file's bytes: each mesh becomes convex pieces, split along
    /// its axes where it is concave (one for a convex mesh), each a hull
    /// ([`SerialChain::hulls`], which decide near contact) with the capsule
    /// around it (the quick first test). The pieces cover the mesh's
    /// surface, so a link is fuller than its mesh only where a piece is
    /// fuller than its part. An OBJ of vertices alone becomes their hull.
    /// If any mesh cannot be
    /// loaded or read, the chain keeps the sphere chain, as without
    /// meshes.
    ///
    /// # Errors
    ///
    /// As [`Self::from_urdf`].
    pub fn from_urdf_with_meshes(
        xml: &str,
        base_link: &str,
        tip_link: &str,
        load: &dyn Fn(&str) -> Option<Vec<u8>>,
    ) -> Result<Self, UrdfError> {
        Self::parse_urdf_loading(xml, base_link, tip_link, Some(load)).map(|(chain, _)| chain)
    }

    /// The arm in the URDF file at `path`, its links found
    /// ([`Self::urdf_arm_ends`]) unless `ends` names them, with its mesh
    /// collision geometry ([`Self::from_urdf_with_meshes`]). Mesh files are
    /// found as written: `package://PKG/rest` in a directory `PKG` above
    /// the URDF, beside it, or under a share directory of
    /// `AMENT_PREFIX_PATH` or a directory of `ROS_PACKAGE_PATH`;
    /// `file://` and plain paths as given or beside the URDF.
    ///
    /// # Errors
    ///
    /// [`UrdfError::Malformed`] when the file cannot be read, or as
    /// [`Self::from_urdf`].
    pub fn from_urdf_file(
        path: &std::path::Path,
        ends: Option<(&str, &str)>,
    ) -> Result<Self, UrdfError> {
        let xml = std::fs::read_to_string(path)
            .map_err(|e| UrdfError::Malformed(format!("{}: {e}", path.display())))?;
        let dir = path.parent().unwrap_or(std::path::Path::new("."));
        Self::from_urdf_beside(&xml, ends, dir)
    }

    /// [`Self::from_urdf_file`] for a URDF given as text (a
    /// `robot_description`), its meshes found as if the file were in `dir`.
    ///
    /// # Errors
    ///
    /// As [`Self::from_urdf`].
    pub fn from_urdf_beside(
        xml: &str,
        ends: Option<(&str, &str)>,
        dir: &std::path::Path,
    ) -> Result<Self, UrdfError> {
        let (base, tip) = match ends {
            Some((b, t)) => (b.to_owned(), t.to_owned()),
            None => Self::urdf_arm_ends(xml)?,
        };
        let dir = dir.to_path_buf();
        let load = move |file: &str| resolve_mesh(&dir, file).and_then(|p| std::fs::read(p).ok());
        Self::from_urdf_with_meshes(xml, &base, &tip, &load)
    }

    /// The arm a URDF most likely describes, without naming its links:
    /// [`Self::from_urdf`] between [`Self::urdf_arm_ends`].
    ///
    /// # Errors
    ///
    /// As [`Self::from_urdf`].
    pub fn from_urdf_arm(xml: &str) -> Result<Self, UrdfError> {
        let (base, tip) = Self::urdf_arm_ends(xml)?;
        Self::from_urdf(xml, &base, &tip)
    }

    /// The base and tip links of the arm a URDF most likely describes. The
    /// base is the root link (the one no joint has as its child). From it
    /// the path follows the only child joint of each link; past the first
    /// moving joint it stops at the first link with several (a hand with
    /// two fingers, a gripper with a jaw and a tool frame) or none, and
    /// before that it takes the branch leading to the most moving joints.
    /// The tip is where it stops, so fingers and jaws are left out.
    ///
    /// # Errors
    ///
    /// [`UrdfError::Xml`] or [`UrdfError::Malformed`] for a malformed URDF,
    /// [`UrdfError::Malformed`] when no single root link exists.
    pub fn urdf_arm_ends(xml: &str) -> Result<(String, String), UrdfError> {
        let doc = Document::parse(xml).map_err(|e| UrdfError::Xml(e.to_string()))?;
        let robot = doc.root_element();
        if !robot.has_tag_name("robot") {
            return Err(UrdfError::Xml("root element is not <robot>".into()));
        }
        let joints: Vec<UrdfJoint> = robot
            .children()
            .filter(|n| n.has_tag_name("joint"))
            .map(parse_joint)
            .collect::<Result<_, _>>()?;
        let links: Vec<&str> = robot
            .children()
            .filter(|n| n.has_tag_name("link"))
            .filter_map(|n| n.attribute("name"))
            .collect();
        let roots: Vec<&str> = links
            .iter()
            .copied()
            .filter(|l| !joints.iter().any(|j| j.child == *l))
            .collect();
        let [root] = roots[..] else {
            return Err(UrdfError::Malformed(format!(
                "expected one root link, found {}",
                roots.len()
            )));
        };
        let moving = |j: &UrdfJoint| {
            matches!(j.kind.as_str(), "revolute" | "continuous" | "prismatic") && !j.mimic
        };
        let children =
            |l: &str| -> Vec<&UrdfJoint> { joints.iter().filter(|j| j.parent == l).collect() };
        // moving joints below a link, along its deepest branch
        fn depth(
            l: &str,
            kids: &dyn Fn(&str) -> Vec<usize>,
            joints: &[UrdfJoint],
            moving: &dyn Fn(&UrdfJoint) -> bool,
            guard: usize,
        ) -> usize {
            if guard == 0 {
                return 0;
            }
            kids(l)
                .into_iter()
                .map(|k| {
                    usize::from(moving(&joints[k]))
                        + depth(&joints[k].child, kids, joints, moving, guard - 1)
                })
                .max()
                .unwrap_or(0)
        }
        let kids = |l: &str| -> Vec<usize> {
            (0..joints.len())
                .filter(|&k| joints[k].parent == l)
                .collect()
        };
        let mut link = root;
        let mut seen_moving = false;
        for _ in 0..joints.len() {
            let next = children(link);
            if next.is_empty() || (seen_moving && next.len() > 1) {
                break;
            }
            let j = next
                .iter()
                .max_by_key(|j| {
                    usize::from(moving(j)) + depth(&j.child, &kids, &joints, &moving, joints.len())
                })
                .expect("not empty");
            seen_moving |= moving(j);
            link = &j.child;
        }
        Ok((root.to_owned(), link.to_owned()))
    }

    /// [`Self::from_urdf`] with [`SerialChain::hulls`] from `hulls`: lines
    /// `hull LINK` each followed by the hull's vertices `x y z` (m) in URDF
    /// link `LINK`'s frame, one per line (`#` comments), as
    /// `assets/panda_hulls.txt` and `bench/moveit/fit_hulls.py`. Links off
    /// the base-to-tip path are skipped.
    ///
    /// # Errors
    ///
    /// As [`Self::from_urdf`], or [`UrdfError::Malformed`] for a malformed
    /// hull list.
    pub fn from_urdf_with_hulls(
        xml: &str,
        base_link: &str,
        tip_link: &str,
        hulls: &str,
    ) -> Result<Self, UrdfError> {
        let (mut chain, attached) = Self::parse_urdf(xml, base_link, tip_link)?;
        for (name, vertices, faces) in
            crate::hull::parse_hulls(hulls).map_err(UrdfError::Malformed)?
        {
            let Some((_, link, pose)) = attached.iter().find(|a| a.0 == name) else {
                continue;
            };
            chain.hulls.push(crate::ConvexHull::new(
                *link,
                &name,
                vertices.iter().map(|v| pose.transform_point3(*v)).collect(),
                &faces,
            ));
        }
        Ok(chain)
    }

    /// The chain and every link on its path, with the chain link it is
    /// fixed to and its pose in that link's frame.
    #[allow(clippy::type_complexity)]
    fn parse_urdf(
        xml: &str,
        base_link: &str,
        tip_link: &str,
    ) -> Result<(Self, Vec<(String, usize, DAffine3)>), UrdfError> {
        Self::parse_urdf_loading(xml, base_link, tip_link, None)
    }

    /// [`Self::parse_urdf`], reading `<mesh>` collision geometry through
    /// `load` (file name as written to bytes) when given.
    #[allow(clippy::type_complexity)]
    fn parse_urdf_loading(
        xml: &str,
        base_link: &str,
        tip_link: &str,
        load: Option<&dyn Fn(&str) -> Option<Vec<u8>>>,
    ) -> Result<(Self, Vec<(String, usize, DAffine3)>), UrdfError> {
        let doc = Document::parse(xml).map_err(|e| UrdfError::Xml(e.to_string()))?;
        let robot = doc.root_element();
        if !robot.has_tag_name("robot") {
            return Err(UrdfError::Xml("root element is not <robot>".into()));
        }
        let joints: Vec<UrdfJoint> = robot
            .children()
            .filter(|n| n.has_tag_name("joint"))
            .map(parse_joint)
            .collect::<Result<_, _>>()?;
        // walk up from the tip through each link's parent joint
        let no_path = || UrdfError::NoPath {
            base: base_link.to_owned(),
            tip: tip_link.to_owned(),
        };
        let mut path = Vec::new();
        let mut link = tip_link;
        while link != base_link {
            let j = joints
                .iter()
                .find(|j| j.child == link)
                .ok_or_else(no_path)?;
            if path.len() > joints.len() {
                return Err(no_path());
            }
            path.push(j);
            link = &j.parent;
        }
        path.reverse();

        let mut chain = SerialChain {
            base: DAffine3::IDENTITY,
            joints: Vec::new(),
            tool: DAffine3::IDENTITY,
            link_radius_m: 0.05,
            capsules: Vec::new(),
            self_collision_pairs: Vec::new(),
            hulls: Vec::new(),
        };
        // every link on the path, with the chain link it is fixed to and
        // its pose in that link's frame
        let mut attached = vec![(base_link, 0usize, DAffine3::IDENTITY)];
        let mut pending = DAffine3::IDENTITY;
        for j in path {
            let kind = match j.kind.as_str() {
                "fixed" => {
                    pending *= j.origin;
                    attached.push((&j.child, chain.joints.len(), pending));
                    continue;
                }
                "revolute" | "continuous" => JointKind::Revolute,
                "prismatic" => JointKind::Prismatic,
                other => {
                    return Err(UrdfError::Unsupported {
                        joint: j.name.clone(),
                        what: format!("type `{other}`"),
                    })
                }
            };
            if j.mimic {
                return Err(UrdfError::Unsupported {
                    joint: j.name.clone(),
                    what: "<mimic>".into(),
                });
            }
            let (mut lower, mut upper, velocity) = match (j.kind.as_str(), j.limit) {
                ("continuous", l) => (
                    -std::f64::consts::PI,
                    std::f64::consts::PI,
                    l.map_or(0.0, |l| l.2),
                ),
                (_, Some(l)) => l,
                (_, None) => {
                    return Err(UrdfError::Malformed(format!(
                        "{} joint `{}` has no <limit>",
                        j.kind, j.name
                    )))
                }
            };
            // within the soft limits, as MoveIt plans (where they are
            // inside the hard ones)
            if let (Some((lo, hi)), false) = (j.soft, j.kind == "continuous") {
                if lo <= hi {
                    lower = lower.max(lo);
                    upper = upper.min(hi);
                }
            }
            if lower.partial_cmp(&upper).is_none_or(|o| o.is_gt()) {
                return Err(UrdfError::Malformed(format!(
                    "joint `{}` has lower limit {lower} above upper {upper}",
                    j.name
                )));
            }
            chain.joints.push(Joint {
                name: j.name.clone(),
                kind,
                placement: JointPlacement::Origin {
                    origin: pending * j.origin,
                    axis: j.axis,
                },
                lower,
                upper,
                max_velocity: if velocity > 0.0 { velocity } else { 1.0 },
            });
            pending = DAffine3::IDENTITY;
            attached.push((&j.child, chain.joints.len(), pending));
        }
        chain.tool = pending;
        let last = chain.joints.len();
        add_links_beyond_tip(&joints, &mut attached, last);
        let owned: Vec<(String, usize, DAffine3)> = attached
            .iter()
            .map(|&(name, link, pose)| (name.to_owned(), link, pose))
            .collect();
        if let Some((capsules, hulls)) = collision_geometry(robot, &attached, load)? {
            chain.capsules = capsules;
            chain.hulls = hulls;
        }
        Ok((chain, owned))
    }

    /// Sets [`SerialChain::self_collision_pairs`] from an SRDF, as MoveIt
    /// does: every pair of [`SerialChain::capsules`] on different chain
    /// links, except pairs whose URDF links the SRDF lists under
    /// `<disable_collisions>`.
    ///
    /// # Errors
    ///
    /// [`UrdfError`] when the SRDF is malformed or the chain has no
    /// capsules.
    pub fn with_srdf_self_collision(mut self, srdf: &str) -> Result<Self, UrdfError> {
        let doc = Document::parse(srdf).map_err(|e| UrdfError::Xml(e.to_string()))?;
        if self.capsules.is_empty() {
            return Err(UrdfError::Malformed(
                "SRDF self-collision needs URDF collision primitives".into(),
            ));
        }
        let mut disabled = Vec::new();
        for d in doc
            .root_element()
            .children()
            .filter(|n| n.has_tag_name("disable_collisions"))
        {
            match (d.attribute("link1"), d.attribute("link2")) {
                (Some(a), Some(b)) => disabled.push((a, b)),
                _ => {
                    return Err(UrdfError::Malformed(
                        "<disable_collisions> needs link1 and link2".into(),
                    ))
                }
            }
        }
        let caps = &self.capsules;
        let off = |a: &str, b: &str| {
            disabled
                .iter()
                .any(|&(x, y)| (x == a && y == b) || (x == b && y == a))
        };
        self.self_collision_pairs = (0..caps.len())
            .flat_map(|i| (i + 1..caps.len()).map(move |j| (i, j)))
            .filter(|&(i, j)| {
                caps[i].link != caps[j].link && !off(&caps[i].link_name, &caps[j].link_name)
            })
            .collect();
        Ok(self)
    }
}

/// Adds the links beyond the tip (fingers, a jaw) to `attached`: they ride
/// on chain link `last`, at their joints' zero clamped into the limits
/// (closed, as MoveIt's default).
fn add_links_beyond_tip<'a>(
    joints: &'a [UrdfJoint],
    attached: &mut Vec<(&'a str, usize, DAffine3)>,
    last: usize,
) {
    // from the tip, through every link added after it
    let mut k = attached.len() - 1;
    while k < attached.len() {
        let (parent, _, parent_pose) = attached[k];
        for j in joints.iter().filter(|j| j.parent == parent) {
            if attached.iter().any(|a| a.0 == j.child) {
                continue;
            }
            let q = j
                .limit
                .map_or(0.0, |(lo, hi, _)| 0.0f64.clamp(lo, hi.max(lo)));
            let motion = match j.kind.as_str() {
                "revolute" | "continuous" => DAffine3::from_axis_angle(j.axis, q),
                "prismatic" => DAffine3::from_translation(j.axis * q),
                _ => DAffine3::IDENTITY,
            };
            attached.push((&j.child, last, parent_pose * j.origin * motion));
        }
        k += 1;
    }
}

/// The capsules and hulls of the collision geometry of the `attached`
/// links, or `None` where some of it is not read (the chain then keeps
/// its sphere chain).
#[allow(clippy::type_complexity)]
fn collision_geometry(
    robot: Node<'_, '_>,
    attached: &[(&str, usize, DAffine3)],
    load: Option<&dyn Fn(&str) -> Option<Vec<u8>>>,
) -> Result<Option<(Vec<Capsule>, Vec<crate::ConvexHull>)>, UrdfError> {
    let (mut capsules, mut hulls) = (Vec::new(), Vec::new());
    for &(name, link, pose) in attached {
        let Some(node) = robot
            .children()
            .find(|n| n.has_tag_name("link") && n.attribute("name") == Some(name))
        else {
            continue;
        };
        let capsule = |(a, b, r): LinkCapsule| Capsule {
            link,
            link_name: name.to_owned(),
            a_m: pose.transform_point3(a),
            b_m: pose.transform_point3(b),
            radius_m: r,
        };
        for c in link_collisions(node)? {
            match c {
                LinkCollision::Capsule(c) => capsules.push(capsule(c)),
                LinkCollision::Mesh {
                    file,
                    scale,
                    origin,
                } => {
                    // a mesh that cannot be read: the sphere chain for all
                    let Some((points, tris)) = load.and_then(|l| l(&file)).and_then(|b| {
                        let points = crate::mesh::mesh_vertices(&b).ok()?;
                        Some((points, crate::mesh::mesh_triangles(&b).ok()?))
                    }) else {
                        return Ok(None);
                    };
                    let place = |p: DVec3| origin.transform_point3(p * scale);
                    // convex pieces of the surface, or the hull of the
                    // points of a mesh without triangles
                    let pieces = if tris.is_empty() {
                        let placed: Vec<DVec3> = points.iter().map(|p| place(*p)).collect();
                        let (vertices, faces) = crate::mesh::bounding_hull(&placed);
                        vec![crate::mesh::Piece {
                            vertices,
                            faces,
                            triangles: Vec::new(),
                        }]
                    } else {
                        let placed: Vec<[DVec3; 3]> = tris.iter().map(|t| t.map(place)).collect();
                        crate::mesh::convex_pieces(&placed)
                    };
                    for piece in pieces {
                        capsules.push(capsule(crate::mesh::enclosing_capsule(&piece.vertices)));
                        let to_link = |v: DVec3| pose.transform_point3(v);
                        let in_link: Vec<DVec3> =
                            piece.vertices.iter().map(|v| to_link(*v)).collect();
                        let mut hull = crate::ConvexHull::new(link, name, in_link, &piece.faces);
                        hull.capsule = Some(capsules.len() - 1);
                        if !piece.triangles.is_empty() {
                            hull.set_surface(
                                piece.triangles.iter().map(|t| t.map(to_link)).collect(),
                            );
                        }
                        hulls.push(hull);
                    }
                }
                LinkCollision::Other => return Ok(None),
            }
        }
    }
    Ok(Some((capsules, hulls)))
}

/// Where the mesh file `file`, as a URDF beside `dir` names it, is.
fn resolve_mesh(dir: &std::path::Path, file: &str) -> Option<std::path::PathBuf> {
    use std::path::PathBuf;
    let existing = |p: PathBuf| p.is_file().then_some(p);
    if let Some(rest) = file.strip_prefix("package://") {
        let (pkg, inner) = rest.split_once('/')?;
        // a directory named after the package above the URDF, or beside it
        let mut up = Some(dir);
        while let Some(d) = up {
            if d.file_name().is_some_and(|n| n == pkg) {
                if let Some(p) = existing(d.join(inner)) {
                    return Some(p);
                }
            }
            if let Some(p) = existing(d.join(pkg).join(inner)) {
                return Some(p);
            }
            up = d.parent();
        }
        let roots = std::env::var("AMENT_PREFIX_PATH")
            .into_iter()
            .flat_map(|v| {
                v.split(':')
                    .map(|r| PathBuf::from(r).join("share"))
                    .collect::<Vec<_>>()
            })
            .chain(
                std::env::var("ROS_PACKAGE_PATH")
                    .into_iter()
                    .flat_map(|v| v.split(':').map(PathBuf::from).collect::<Vec<_>>()),
            );
        for r in roots {
            if let Some(p) = existing(r.join(pkg).join(inner)) {
                return Some(p);
            }
        }
        return None;
    }
    let plain = file.strip_prefix("file://").unwrap_or(file);
    existing(PathBuf::from(plain)).or_else(|| existing(dir.join(plain)))
}

#[cfg(test)]
mod tests {
    use super::*;

    const TWO_LINK: &str = r#"<?xml version="1.0"?>
<robot name="two">
  <link name="base"/><link name="a"/><link name="b"/><link name="tip"/>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="a"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" velocity="2"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="a"/><child link="b"/>
    <origin xyz="0.2 0 0" rpy="0 1.5707963267948966 0"/><axis xyz="0 0 1"/>
    <limit lower="0" upper="0.3" velocity="0.5"/>
    <safety_controller k_position="10" k_velocity="1" soft_lower_limit="-0.1" soft_upper_limit="0.25"/>
  </joint>
  <joint name="flange" type="fixed">
    <parent link="b"/><child link="tip"/><origin xyz="0 0 0.1"/>
  </joint>
</robot>"#;

    #[test]
    fn reads_revolute_prismatic_and_fixed_joints() {
        let c = SerialChain::from_urdf(TWO_LINK, "base", "tip").unwrap();
        assert_eq!(c.dof(), 2);
        assert_eq!(c.joints[1].kind, JointKind::Prismatic);
        // within the soft limits where they are inside the hard ones
        assert_eq!((c.joints[0].lower, c.joints[0].upper), (-2.0, 2.0));
        assert_eq!((c.joints[1].lower, c.joints[1].upper), (0.0, 0.25));
        // q = 0: up 0.5, out 0.2, then the slide axis (z turned to +x) and
        // the 0.1 flange along it
        let p = c.end_effector(&[0.0, 0.0]).translation;
        assert!(p.distance(DVec3::new(0.3, 0.0, 0.5)) < 1e-12, "{p}");
        // sliding 0.2 and turning the shoulder a quarter turn
        let p = c
            .end_effector(&[std::f64::consts::FRAC_PI_2, 0.2])
            .translation;
        assert!(p.distance(DVec3::new(0.0, 0.5, 0.5)) < 1e-12, "{p}");
    }

    #[test]
    fn pose_ik_drives_prismatic_joints() {
        let c = SerialChain::from_urdf(TWO_LINK, "base", "tip").unwrap();
        let target = DVec3::new(0.0, 0.42, 0.5);
        let (q, residual) = c.solve_position_ik(target, &[1.0, 0.0], 200).unwrap();
        assert!(residual < 1e-6, "{residual} at {q:?}");
        let ik = c
            .solve_pose_ik(c.end_effector(&[0.4, 0.25]), &[0.0, 0.1], 200)
            .unwrap();
        assert!(ik.position_error_m < 1e-7, "{ik:?}");
    }

    #[test]
    fn collision_primitives_become_capsules() {
        let xml = TWO_LINK
            .replace(
                r#"<link name="a"/>"#,
                r#"<link name="a"><collision><origin xyz="0.1 0 0" rpy="0 1.5707963267948966 0"/>
                   <geometry><cylinder radius="0.04" length="0.2"/></geometry></collision></link>"#,
            )
            .replace(
                r#"<link name="tip"/>"#,
                r#"<link name="tip"><collision><origin xyz="0 0 0.02"/>
                   <geometry><sphere radius="0.03"/></geometry></collision>
                   <collision><geometry><box size="0.02 0.1 0.04"/></geometry></collision></link>"#,
            );
        let c = SerialChain::from_urdf(&xml, "base", "tip").unwrap();
        assert_eq!(c.capsules.len(), 3);
        let cyl = &c.capsules[0];
        assert_eq!((cyl.link, cyl.link_name.as_str()), (1, "a"));
        assert!(cyl.a_m.abs_diff_eq(DVec3::ZERO, 1e-12));
        assert!(cyl.b_m.abs_diff_eq(DVec3::new(0.2, 0.0, 0.0), 1e-12));
        assert!((cyl.radius_m - 0.04).abs() < 1e-12);
        // the tip is fixed to link 2, 0.1 along its z
        let sph = &c.capsules[1];
        assert_eq!(sph.link, 2);
        assert!(sph.a_m.abs_diff_eq(DVec3::new(0.0, 0.0, 0.12), 1e-12));
        assert_eq!(sph.a_m, sph.b_m);
        // box: capsule along its longest (y) edge, radius its half diagonal
        let bx = &c.capsules[2];
        assert!((bx.a_m - bx.b_m).abs_diff_eq(DVec3::new(0.0, -0.1, 0.0), 1e-12));
        assert!((bx.radius_m - 0.5 * 0.02f64.hypot(0.04)).abs() < 1e-12);
        // a mesh anywhere on the path: no capsules at all
        let mesh = xml.replace(
            r#"<link name="b"/>"#,
            r#"<link name="b"><collision><geometry><mesh filename="b.stl"/></geometry></collision></link>"#,
        );
        assert!(SerialChain::from_urdf(&mesh, "base", "tip")
            .unwrap()
            .capsules
            .is_empty());
        // SRDF: the only cross-link pair, unless disabled
        let srdf = |body: &str| format!("<robot name=\"two\">{body}</robot>");
        let on = c.clone().with_srdf_self_collision(&srdf("")).unwrap();
        assert_eq!(on.self_collision_pairs, vec![(0, 1), (0, 2)]);
        let off = c
            .with_srdf_self_collision(&srdf(r#"<disable_collisions link1="tip" link2="a"/>"#))
            .unwrap();
        assert!(off.self_collision_pairs.is_empty());
    }

    #[test]
    fn reports_what_is_wrong() {
        assert!(matches!(
            SerialChain::from_urdf(TWO_LINK, "base", "nowhere"),
            Err(UrdfError::NoPath { .. })
        ));
        assert!(matches!(
            SerialChain::from_urdf("<robot", "a", "b"),
            Err(UrdfError::Xml(_))
        ));
        let floating = TWO_LINK.replace("type=\"prismatic\"", "type=\"floating\"");
        assert!(matches!(
            SerialChain::from_urdf(&floating, "base", "tip"),
            Err(UrdfError::Unsupported { .. })
        ));
    }

    /// An L of two 4 cm bars, 20 cm long, as an OBJ with faces.
    fn l_obj() -> String {
        let mut obj = String::new();
        for (n, (lo, hi)) in [
            ([0.0, 0.0, 0.0], [0.2, 0.04, 0.04]),
            ([0.0, 0.0, 0.0], [0.04, 0.04, 0.2]),
        ]
        .into_iter()
        .enumerate()
        {
            for i in 0..8 {
                let c = |k: usize, b: usize| if i & b == 0 { lo[k] } else { hi[k] };
                obj += &format!("v {} {} {}\n", c(0, 1), c(1, 2), c(2, 4));
            }
            for q in [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ] {
                let b = 8 * n + 1;
                obj += &format!("f {} {} {} {}\n", b + q[0], b + q[1], b + q[2], b + q[3]);
            }
        }
        obj
    }

    /// An OBJ of closed boxes, each given by its corners.
    fn boxes_obj(boxes: &[([f64; 3], [f64; 3])]) -> String {
        let mut obj = String::new();
        for (n, (lo, hi)) in boxes.iter().enumerate() {
            for i in 0..8 {
                let c = |k: usize, b: usize| if i & b == 0 { lo[k] } else { hi[k] };
                obj += &format!("v {} {} {}\n", c(0, 1), c(1, 2), c(2, 4));
            }
            for q in [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ] {
                let b = 8 * n + 1;
                obj += &format!("f {} {} {} {}\n", b + q[0], b + q[1], b + q[2], b + q[3]);
            }
        }
        obj
    }

    #[test]
    fn a_plate_in_a_slot_inside_the_hull_is_judged_by_the_meshes() {
        // a block with a slot 10 mm wide and 4 mm deep along its top (too
        // little to cut: its hull covers the slot), and a 2 mm plate on
        // another link reaching 2 mm short of the slot's floor
        let slot = boxes_obj(&[
            ([0.0, 0.0, 0.0], [0.06, 0.06, 0.016]),
            ([0.0, 0.0, 0.016], [0.025, 0.06, 0.02]),
            ([0.035, 0.0, 0.016], [0.06, 0.06, 0.02]),
        ]);
        let plate = boxes_obj(&[([-0.001, 0.01, 0.018], [0.001, 0.05, 0.06])]);
        let urdf = r#"<robot name="s">
            <link name="a"><collision><geometry><mesh filename="slot.obj"/></geometry></collision></link>
            <link name="m"/>
            <link name="b"><collision><geometry><mesh filename="plate.obj"/></geometry></collision></link>
            <joint name="j1" type="revolute"><parent link="a"/><child link="m"/>
              <origin xyz="0.03 0 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" velocity="1"/></joint>
            <joint name="j2" type="revolute"><parent link="m"/><child link="b"/>
              <axis xyz="0 0 1"/><limit lower="-1" upper="1" velocity="1"/></joint>
            </robot>"#;
        let load = |f: &str| {
            Some(
                if f == "slot.obj" {
                    slot.clone()
                } else {
                    plate.clone()
                }
                .into_bytes(),
            )
        };
        let mut arm = SerialChain::from_urdf_with_meshes(urdf, "a", "b", &load).unwrap();
        let (a, b) = (
            arm.capsules
                .iter()
                .position(|c| c.link_name == "a")
                .unwrap(),
            arm.capsules
                .iter()
                .position(|c| c.link_name == "b")
                .unwrap(),
        );
        assert_eq!(arm.hulls.iter().filter(|h| h.link_name == "a").count(), 1);
        arm.self_collision_pairs = vec![(a, b)];
        let q = [0.0, 0.0];
        let frames = arm.link_frames(&q);
        let world = |name: &str| -> Vec<DVec3> {
            let h = arm.hulls.iter().find(|h| h.link_name == name).unwrap();
            h.vertices_m
                .iter()
                .map(|v| frames[h.link].transform_point3(*v))
                .collect()
        };
        // the plate is inside the block's hull ...
        assert!(crate::hull::hull_distance(&world("a"), &world("b")) <= 0.0);
        // ... and 2 mm from its floor: half of that is the clearance
        let c = arm.self_clearance(&q);
        assert!(c > 0.0008 && c <= 0.001 + 1e-9, "{c}");
        // pressed into the floor (the plate turned across the slot), it
        // collides
        let crossed = [0.0, std::f64::consts::FRAC_PI_2];
        assert!(arm.self_clearance(&crossed) <= 0.0);
    }

    #[test]
    fn piece_pairs_are_refined_by_their_own_hulls_and_stay_lower_bounds() {
        // three links, each an L in pieces, folding onto each other
        let link = |name: &str| {
            format!(
                r#"<link name="{name}"><collision><geometry><mesh filename="l.obj"/></geometry></collision></link>"#
            )
        };
        let joint = |name: &str, parent: &str, child: &str, axis: &str| {
            format!(
                r#"<joint name="{name}" type="revolute"><parent link="{parent}"/><child link="{child}"/>
                <origin xyz="0 0 0.22"/><axis xyz="{axis}"/><limit lower="-2.6" upper="2.6" velocity="1"/></joint>"#
            )
        };
        let urdf = format!(
            r#"<robot name="l">{}{}{}{}{}{}</robot>"#,
            link("a"),
            link("b"),
            link("c"),
            joint("j1", "a", "b", "0 1 0"),
            joint("j2", "b", "c", "1 0 0"),
            r#"<link name="d"/><joint name="j3" type="revolute"><parent link="c"/><child link="d"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" velocity="1"/></joint>"#
        );
        let obj = l_obj();
        let load = |_: &str| Some(obj.clone().into_bytes());
        let arm = SerialChain::from_urdf_with_meshes(&urdf, "a", "d", &load)
            .unwrap()
            .with_self_collision(200, 3);
        assert!(arm.hulls.iter().all(|h| h.capsule.is_some()));
        assert!(arm.hulls.len() >= 6, "{} pieces", arm.hulls.len());
        assert!(!arm.self_collision_pairs.is_empty());
        let mut capsules_only = arm.clone();
        capsules_only.hulls.clear();
        let mut rng = robot_foresight::SplitMix64::new(5);
        let mut warm = crate::hull::WarmStarts::default();
        let (mut refined, mut tighter) = (0, 0);
        for _ in 0..400 {
            let q: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            let frames = arm.link_frames(&q);
            let world = |h: &crate::ConvexHull| -> Vec<DVec3> {
                h.vertices_m
                    .iter()
                    .map(|v| frames[h.link].transform_point3(*v))
                    .collect()
            };
            let hull_of = |c: usize| arm.hulls.iter().find(|h| h.capsule == Some(c)).unwrap();
            let gaps = arm.self_gaps(&q);
            let capsule_gaps = capsules_only.self_gaps(&q);
            // refining in order of capsule gaps, until none can be less,
            // finds the least of them all
            let least = gaps.iter().map(|g| 0.5 * g.0).fold(f64::INFINITY, f64::min);
            let ordered = arm.self_clearance_warm(&q, &mut warm);
            assert!((ordered - least).abs() < 1e-9, "{ordered} != {least}");
            for ((&(i, j), &(gap, ..)), &(capsule_gap, ..)) in arm
                .self_collision_pairs
                .iter()
                .zip(&gaps)
                .zip(&capsule_gaps)
            {
                // the exact distance between the two pieces bounds the gap
                let exact = crate::hull::hull_distance(&world(hull_of(i)), &world(hull_of(j)));
                assert!(gap <= exact + 1e-9, "{gap} > {exact}");
                // and the two links' hulls together bound it no more tightly
                let link_min = arm
                    .hulls
                    .iter()
                    .filter(|h| h.link == arm.capsules[i].link)
                    .flat_map(|a| {
                        arm.hulls
                            .iter()
                            .filter(|h| h.link == arm.capsules[j].link)
                            .map(move |b| (a, b))
                    })
                    .map(|(a, b)| crate::hull::hull_distance(&world(a), &world(b)))
                    .fold(f64::INFINITY, f64::min);
                if exact < crate::HULL_REFINE_M {
                    refined += 1;
                    // beyond what the capsule and the links' hulls give
                    if gap > capsule_gap.max(link_min) + 1e-4 {
                        tighter += 1;
                    }
                }
            }
        }
        assert!(refined > 100, "{refined}");
        assert!(
            tighter > 10,
            "{tighter} of {refined} tighter than capsules and links"
        );
    }
}
