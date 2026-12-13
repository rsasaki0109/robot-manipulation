//! Serial chains from URDF.
//!
//! [`SerialChain::from_urdf`] walks the kinematic tree from a base link to
//! a tip link and keeps that path: revolute, continuous and prismatic
//! joints become [`Joint`]s with [`JointPlacement::Origin`]; fixed joints are
//! folded into the next moving joint's origin, or into the tool offset when
//! they come after the last one. Visual and collision geometry is not read:
//! the chain's collision model stays a sphere chain of
//! [`SerialChain::link_radius_m`] along the links.

use glam::{DAffine3, DMat3, DVec3};
use roxmltree::{Document, Node};

use crate::{Joint, JointKind, JointPlacement, SerialChain};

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
    let origin = match child(node, "origin") {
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
    };
    let axis = match child(node, "axis").and_then(|a| a.attribute("xyz")) {
        None => DVec3::X,
        Some(s) => {
            let v = numbers(s, 3, "axis xyz")?;
            let a = DVec3::new(v[0], v[1], v[2]);
            if a.length() < 1e-9 {
                return Err(UrdfError::Malformed(format!(
                    "joint `{name}` has a zero axis"
                )));
            }
            a.normalize()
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
    Ok(UrdfJoint {
        name,
        kind,
        parent,
        child: child_link,
        origin,
        axis,
        limit,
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
            self_collision_pairs: Vec::new(),
        };
        let mut pending = DAffine3::IDENTITY;
        for j in path {
            let kind = match j.kind.as_str() {
                "fixed" => {
                    pending *= j.origin;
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
            let (lower, upper, velocity) = match (j.kind.as_str(), j.limit) {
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
        }
        chain.tool = pending;
        Ok(chain)
    }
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
        assert_eq!((c.joints[1].lower, c.joints[1].upper), (0.0, 0.3));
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
}
