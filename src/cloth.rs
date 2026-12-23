//! A cloth (a towel, a napkin) for pinch-and-fold manipulation.
//!
//! [`Cloth`] is a grid of particles simulated with small-step XPBD
//! (Macklin et al., 2019): every frame is split into substeps, each of
//! which predicts the particles under gravity and then projects the
//! constraints once.
//!
//! - **Stretch** and **shear**: distance constraints along the grid edges
//!   and diagonals keep the cloth from stretching (woven cloth barely
//!   does).
//! - **Bending**: soft distance constraints between particles two apart
//!   (and soft shear, since a fold across a diagonal bends those too) let
//!   it fold and drape. Their rest lengths creep toward the current shape
//!   ([`Cloth::bend_set_s`]), so folds and crumples stay put as a towel's
//!   do instead of springing back open; slowly off the table
//!   ([`Cloth::bend_set_air_s`]), so a hanging cloth drapes out under its
//!   own weight however slowly it is moved.
//! - **Contact**: the table pushes particles up to half the cloth's
//!   thickness above it, with Coulomb friction from their weight; the
//!   cloth keeps out of itself by keeping particles a thickness apart
//!   (found through a spatial hash), so a fold lies on top of the layer
//!   below instead of sinking through it.
//! - **Pinch**: [`Cloth::grasp`] takes the particle nearest the fingertips
//!   and makes it follow them until [`Cloth::release`].
//!
//! Speeds are capped at a fifth of the thickness per substep (Müller's
//! cap against tunnelling), 1.8 m/s with the defaults.
//!
//! [`Cloth::choose_spread`] spreads a crumpled cloth out again by
//! looking ahead: it tries pulling corners and edge points to where a flat
//! cloth would have them, in simulation, and keeps the move that covers
//! the most table.
//!
//! What it does not model: the arm and the fingers touch the cloth only at
//! the pinched particle (anything else passes through the gripper), and
//! the cloth has no thickness between particles, so a corner can slip
//! through a gap in another layer if it is driven hard enough.

use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};

/// Gravity, m/s².
/// Shear compliance, m/N.
const SOFT_COMPLIANCE: f64 = 2e-2;
/// Default bending compliance, m/N: a towel bends under its own weight.
const BEND_COMPLIANCE: f64 = 0.5;

/// Default [`Cloth::bend_set_s`], s.
const SET_S: f64 = 0.3;
/// Default [`Cloth::bend_set_air_s`], s.
const SET_AIR_S: f64 = 3.0;
/// Bends within this of the table set in [`Cloth::bend_set_s`] (m).
const SET_BAND_M: f64 = 0.05;

const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -9.81);
/// Sea-level air (kg/m³), for [`Cloth::air_density`].
pub const AIR_DENSITY: f64 = 1.2;
/// Drag coefficient of a cloth face moving broadside through air: a flat
/// plate's (about 1.2 at the Reynolds numbers of a falling towel).
pub const AIR_DRAG_COEFFICIENT: f64 = 1.2;

/// A distance constraint between two particles.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct Link {
    a: u32,
    b: u32,
    rest: f64,
    /// XPBD compliance (inverse stiffness), m/N.
    compliance: f64,
    /// Its length in the flat cloth.
    flat: f64,
}

/// The pinched particle and where it sits relative to the fingertips.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct Pinch {
    /// Which gripper holds it.
    hand: usize,
    particle: usize,
    offset: DVec3,
    /// Where the fingertips were at the end of the last step.
    at: DVec3,
}

/// A rectangular cloth lying on a table, simulated with XPBD.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Cloth {
    nx: usize,
    ny: usize,
    spacing: f64,
    positions: Vec<DVec3>,
    velocities: Vec<DVec3>,
    inv_mass: Vec<f64>,
    links: Vec<Link>,
    /// Particle triples along rows and columns kept straight by
    /// [`Cloth::set_stiffness`], with their XPBD compliance; empty for a
    /// limp cloth.
    #[serde(default)]
    straights: Vec<[u32; 3]>,
    #[serde(default)]
    straight_compliance: f64,
    #[serde(default)]
    pinches: Vec<Pinch>,
    /// The table's height, m.
    pub ground_z: f64,
    /// Cloth thickness, m: particles rest half of it above the table and
    /// keep this far from each other.
    pub thickness_m: f64,
    /// Coulomb friction coefficient against the table and between layers.
    pub friction: f64,
    /// Fraction of velocity lost per second, every way alike (the
    /// cloth's own internal friction, and air drag where `air_density`
    /// is 0).
    pub damping: f64,
    /// Density of the air (kg/m³) pressing on the cloth's faces as they
    /// move through it ([`AIR_DRAG_COEFFICIENT`]); 0, the default, for none.
    #[serde(default)]
    pub air_density: f64,
    /// Substeps per [`Cloth::step`].
    pub substeps: usize,
    /// Constraint passes per substep.
    pub iterations: usize,
    /// Seconds a bend takes to set where the cloth lies on the table (its
    /// rest shape creeps toward the current one with this time constant),
    /// so a fold or a crumple stays put the way a towel's do; infinite for
    /// an elastic cloth.
    pub bend_set_s: f64,
    /// Seconds a bend takes to set off the table: a hanging cloth's bends
    /// mostly relax under its own weight before they set (a crease sets
    /// where it is pressed, not where it hangs).
    pub bend_set_air_s: f64,
}

impl Cloth {
    /// A flat `nx × ny` cloth with particles `spacing` apart, centred on
    /// `centre` in x and y and lying on the table at `ground_z`.
    ///
    /// `mass_kg` is spread evenly over the particles. Defaults model a
    /// cotton towel: friction 0.6, and as thick as 0.8 × `spacing`
    /// (thinner and layers would slip through each other between
    /// particles).
    ///
    /// # Panics
    ///
    /// If the grid is smaller than 2 × 2 or the spacing is not positive.
    #[must_use]
    pub fn new(
        nx: usize,
        ny: usize,
        spacing: f64,
        centre: DVec3,
        ground_z: f64,
        mass_kg: f64,
    ) -> Self {
        assert!(nx >= 2 && ny >= 2, "a cloth needs at least 2 × 2 particles");
        assert!(spacing > 0.0, "particle spacing must be positive");
        // Self-contact holds only if particles cannot slip between those of
        // another layer, so the thickness is set by the grid.
        let thickness_m = 0.8 * spacing;
        let corner = DVec3::new(
            centre.x - 0.5 * spacing * (nx - 1) as f64,
            centre.y - 0.5 * spacing * (ny - 1) as f64,
            ground_z + 0.5 * thickness_m,
        );
        let mut positions = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            for i in 0..nx {
                positions.push(corner + DVec3::new(i as f64, j as f64, 0.0) * spacing);
            }
        }
        let n = nx * ny;
        let mut cloth = Self {
            nx,
            ny,
            spacing,
            velocities: vec![DVec3::ZERO; n],
            inv_mass: vec![n as f64 / mass_kg.max(1e-6); n],
            positions,
            links: Vec::new(),
            straights: Vec::new(),
            straight_compliance: 0.0,
            pinches: Vec::new(),
            ground_z,
            thickness_m,
            friction: 0.6,
            damping: 0.5,
            air_density: 0.0,
            substeps: 15,
            iterations: 3,
            bend_set_s: SET_S,
            bend_set_air_s: SET_AIR_S,
        };
        // Stretch links are stiff. Shear (diagonal) and bending (two
        // apart) links are soft: a fold across a diagonal shortens the
        // shear links as much as the bending ones, so a stiff shear link
        // would spring every diagonal fold back open.
        let stretch = 0.0;
        let shear = SOFT_COMPLIANCE;
        let bend = BEND_COMPLIANCE;
        for j in 0..ny {
            for i in 0..nx {
                for (di, dj, compliance) in [
                    (1, 0, stretch),
                    (0, 1, stretch),
                    (1, 1, shear),
                    (-1, 1, shear),
                    (2, 0, bend),
                    (0, 2, bend),
                ] {
                    let (i2, j2) = (i as isize + di, j as isize + dj);
                    if i2 < 0 || i2 >= nx as isize || j2 < 0 || j2 >= ny as isize {
                        continue;
                    }
                    let a = cloth.index(i, j);
                    let b = cloth.index(i2 as usize, j2 as usize);
                    let rest = cloth.positions[a].distance(cloth.positions[b]);
                    cloth.links.push(Link {
                        a: a as u32,
                        b: b as u32,
                        rest,
                        compliance,
                        flat: rest,
                    });
                }
            }
        }
        cloth
    }

    /// Particles along x.
    #[must_use]
    pub fn nx(&self) -> usize {
        self.nx
    }

    /// Particles along y.
    #[must_use]
    pub fn ny(&self) -> usize {
        self.ny
    }

    /// Rest distance between neighbouring particles, m.
    #[must_use]
    pub fn spacing(&self) -> f64 {
        self.spacing
    }

    /// The particle in column `i` and row `j`.
    #[must_use]
    pub fn index(&self, i: usize, j: usize) -> usize {
        j * self.nx + i
    }

    /// Particle positions, row by row (`index(i, j)`).
    #[must_use]
    pub fn positions(&self) -> &[DVec3] {
        &self.positions
    }

    /// The four corners: `(0,0)`, `(nx-1,0)`, `(nx-1,ny-1)`, `(0,ny-1)`.
    #[must_use]
    pub fn corners(&self) -> [usize; 4] {
        let (x, y) = (self.nx - 1, self.ny - 1);
        [
            self.index(0, 0),
            self.index(x, 0),
            self.index(x, y),
            self.index(0, y),
        ]
    }

    /// Triangles of the cloth surface (two per grid cell), for drawing.
    #[must_use]
    pub fn triangles(&self) -> Vec<[u32; 3]> {
        let mut out = Vec::with_capacity(2 * (self.nx - 1) * (self.ny - 1));
        for j in 0..self.ny - 1 {
            for i in 0..self.nx - 1 {
                let a = self.index(i, j) as u32;
                let b = self.index(i + 1, j) as u32;
                let c = self.index(i + 1, j + 1) as u32;
                let d = self.index(i, j + 1) as u32;
                out.push([a, b, c]);
                out.push([a, c, d]);
            }
        }
        out
    }

    /// The particle nearest `p`, and its distance.
    #[must_use]
    pub fn nearest(&self, p: DVec3) -> (usize, f64) {
        self.positions
            .iter()
            .enumerate()
            .map(|(i, x)| (i, x.distance(p)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((0, f64::INFINITY))
    }

    /// The particle within `radius` of `p` that a pinch at `p` would take:
    /// the topmost of those near it, since fingers closing on a fold
    /// catch the upper layer.
    #[must_use]
    pub fn pinchable(&self, p: DVec3, radius: f64) -> Option<usize> {
        let near: Vec<usize> = (0..self.positions.len())
            .filter(|&i| self.positions[i].distance(p) <= radius)
            .collect();
        let top = near
            .iter()
            .map(|&i| self.positions[i].z)
            .fold(f64::NEG_INFINITY, f64::max);
        near.into_iter()
            .filter(|&i| self.positions[i].z >= top - 0.5 * self.thickness_m)
            .min_by(|&a, &b| {
                self.positions[a]
                    .distance(p)
                    .total_cmp(&self.positions[b].distance(p))
            })
    }

    /// The particles a parallel gripper's pads would close on, with the
    /// fingertips at `tip` and the jaws closing along `closing`
    /// (horizontal): those between the open jaws ([`JAWS_OPEN_M`] along
    /// `closing`, [`PAD_WIDTH_M`] across, from just under the fingertips
    /// to [`PAD_HEIGHT_M`] above them), of the top layer there: the one
    /// nearest the fingertips (first) and its neighbours in the weave.
    /// Empty if there is no cloth between the jaws.
    #[must_use]
    pub fn between_jaws(&self, tip: DVec3, closing: DVec3) -> Vec<usize> {
        let c = DVec3::new(closing.x, closing.y, 0.0).normalize_or(DVec3::X);
        let inside: Vec<usize> = (0..self.positions.len())
            .filter(|&i| self.in_jaws(i, tip, c, DVec3::NEG_Z))
            .collect();
        let top = inside
            .iter()
            .map(|&i| self.positions[i].z)
            .fold(f64::NEG_INFINITY, f64::max);
        let mut caught: Vec<usize> = inside
            .iter()
            .copied()
            .filter(|&i| self.positions[i].z >= top - 0.5 * self.thickness_m)
            .collect();
        let near = |a: usize, b: usize| {
            self.positions[a]
                .distance(tip)
                .total_cmp(&self.positions[b].distance(tip))
        };
        let Some(first) = caught.iter().copied().min_by(|&a, &b| near(a, b)) else {
            return caught;
        };
        // the patch of that layer around it: where layers lie close, the
        // pads close on the top one, whose cloth is next to it in the weave
        let (fi, fj) = (first % self.nx, first / self.nx);
        caught = inside
            .into_iter()
            .filter(|&i| (i % self.nx).abs_diff(fi) <= 2 && (i / self.nx).abs_diff(fj) <= 2)
            .collect();
        caught.sort_by(|&a, &b| near(a, b));
        caught
    }

    /// Whether particle `i` lies between the pads of jaws at `tip`,
    /// closing along `closing`, the fingers pointing along `pointing`
    /// (unit, across each other): within the open jaws, the pad width
    /// across, and from just past the fingertips back [`PAD_HEIGHT_M`].
    fn in_jaws(&self, i: usize, tip: DVec3, closing: DVec3, pointing: DVec3) -> bool {
        let d = self.positions[i] - tip;
        let past = self.thickness_m.max(0.005);
        d.dot(closing).abs() <= 0.5 * JAWS_OPEN_M
            && d.dot(pointing.cross(closing)).abs() <= 0.5 * PAD_WIDTH_M
            && (-PAD_HEIGHT_M..=past).contains(&d.dot(pointing))
    }

    /// Gripper `hand`, its fingertips at `tip`, closes its pads on
    /// particle `i` wherever it is (a hanging cloth caught in the air),
    /// the jaws closing along `closing` with the fingers pointing along
    /// `pointing`: it holds `i` and its neighbours in the weave (within two
    /// particles) that lie between the pads, a patch, each where it is
    /// against the fingertips, but none another hand holds. Refused if
    /// another hand holds `i`.
    pub fn grasp_patch_at(
        &mut self,
        hand: usize,
        i: usize,
        tip: DVec3,
        closing: DVec3,
        pointing: DVec3,
    ) -> bool {
        if !self.grasp_particle_at(hand, i, tip) {
            return false;
        }
        let a = pointing.normalize_or(DVec3::NEG_Z);
        let c = (closing - a * closing.dot(a)).normalize_or(a.any_orthonormal_vector());
        let (ci, cj) = (i % self.nx, i / self.nx);
        let more: Vec<usize> = (cj.saturating_sub(2)..(cj + 3).min(self.ny))
            .flat_map(|j| (ci.saturating_sub(2)..(ci + 3).min(self.nx)).map(move |k| (k, j)))
            .map(|(k, j)| self.index(k, j))
            .filter(|&m| m != i && self.in_jaws(m, tip, c, a))
            .filter(|&m| !self.pinches.iter().any(|q| q.particle == m))
            .collect();
        for m in more {
            self.pinches.push(Pinch {
                hand,
                particle: m,
                offset: self.positions[m] - tip,
                at: tip,
            });
            self.velocities[m] = DVec3::ZERO;
        }
        true
    }

    /// Gripper `hand` closes its pads on the cloth: every particle
    /// [`Cloth::between_jaws`] finds (but one another hand holds) is held
    /// where it is against the fingertips, a patch the pads hold flat,
    /// and follows them. Returns the one nearest the fingertips, or `None` if
    /// the jaws close on nothing.
    pub fn grasp_between(&mut self, hand: usize, tip: DVec3, closing: DVec3) -> Option<usize> {
        let caught: Vec<usize> = self
            .between_jaws(tip, closing)
            .into_iter()
            .filter(|&i| {
                !self
                    .pinches
                    .iter()
                    .any(|q| q.hand != hand && q.particle == i)
            })
            .collect();
        let first = *caught.first()?;
        self.pinches.retain(|q| q.hand != hand);
        for i in caught {
            self.pinches.push(Pinch {
                hand,
                particle: i,
                offset: self.positions[i] - tip,
                at: tip,
            });
            self.velocities[i] = DVec3::ZERO;
        }
        Some(first)
    }

    /// Pinches the cloth with fingertips at `p`: the particle
    /// [`Cloth::pinchable`] picks within `radius` then follows the
    /// fingertips. Returns that particle, or `None` (nothing pinched) if
    /// no particle is that close. The gripper is hand 0; see
    /// [`Cloth::grasp_with`] for more than one.
    pub fn grasp(&mut self, p: DVec3, radius: f64) -> Option<usize> {
        self.grasp_with(0, p, radius)
    }

    /// Pinches with gripper `hand` (any number; each holds at most one
    /// particle, and two cannot hold the same one).
    pub fn grasp_with(&mut self, hand: usize, p: DVec3, radius: f64) -> Option<usize> {
        let particle = self.pinchable(p, radius)?;
        if self
            .pinches
            .iter()
            .any(|q| q.hand != hand && q.particle == particle)
        {
            return None;
        }
        self.pinches.retain(|q| q.hand != hand);
        self.pinches.push(Pinch {
            hand,
            particle,
            offset: self.positions[particle] - p,
            at: p,
        });
        self.velocities[particle] = DVec3::ZERO;
        Some(particle)
    }

    /// Gripper `hand`, its fingertips at `tip`, takes particle `i` where
    /// it is, held at its offset from them (a pinch closes on what is
    /// between the fingers, not on where it should have been). Refused if
    /// another hand holds `i`.
    pub fn grasp_particle_at(&mut self, hand: usize, i: usize, tip: DVec3) -> bool {
        if !self.grasp_particle(hand, i) {
            return false;
        }
        if let Some(p) = self.pinches.iter_mut().find(|p| p.hand == hand) {
            p.offset = self.positions[i] - tip;
            p.at = tip;
        }
        true
    }

    /// Gripper `hand` takes particle `i` where it is, whichever layer it
    /// is in: for catching a hanging cloth in the air, where every point
    /// on its outline is exposed. Refused if another hand holds `i`.
    pub fn grasp_particle(&mut self, hand: usize, i: usize) -> bool {
        if i >= self.positions.len()
            || self
                .pinches
                .iter()
                .any(|q| q.hand != hand && q.particle == i)
        {
            return false;
        }
        self.pinches.retain(|q| q.hand != hand);
        let at = self.positions[i];
        self.pinches.push(Pinch {
            hand,
            particle: i,
            offset: DVec3::ZERO,
            at,
        });
        self.velocities[i] = DVec3::ZERO;
        true
    }

    /// Opens every gripper: the pinched particles are free again.
    pub fn release(&mut self) {
        self.pinches.clear();
    }

    /// Opens gripper `hand`.
    pub fn release_hand(&mut self, hand: usize) {
        self.pinches.retain(|q| q.hand != hand);
    }

    /// The particle hand 0 holds, if any.
    #[must_use]
    pub fn pinched(&self) -> Option<usize> {
        self.pinched_by(0)
    }

    /// Every particle gripper `hand` holds, the one it closed on first.
    #[must_use]
    pub fn held_by(&self, hand: usize) -> Vec<usize> {
        self.pinches
            .iter()
            .filter(|q| q.hand == hand)
            .map(|q| q.particle)
            .collect()
    }

    /// The particle gripper `hand` holds, if any.
    #[must_use]
    pub fn pinched_by(&self, hand: usize) -> Option<usize> {
        self.pinches
            .iter()
            .find(|q| q.hand == hand)
            .map(|q| q.particle)
    }

    /// Advances the cloth by `dt` seconds while the fingertips move in a
    /// straight line to `fingertips` (ignored when nothing is pinched):
    /// [`Cloth::step_hands`] with hand 0 alone.
    pub fn step(&mut self, dt: f64, fingertips: DVec3) {
        self.step_hands(dt, &[fingertips]);
    }

    /// Advances the cloth by `dt` seconds while each gripper's fingertips
    /// move in a straight line to `tips[hand]` (a hand with no entry, or
    /// holding nothing, is ignored).
    pub fn step_hands(&mut self, dt: f64, tips: &[DVec3]) {
        if dt <= 0.0 {
            return;
        }
        let n = self.substeps.max(1);
        let h = dt / n as f64;
        let held: Vec<(usize, DVec3, DVec3, DVec3)> = self
            .pinches
            .iter()
            .map(|q| {
                (
                    q.particle,
                    q.offset,
                    q.at,
                    *tips.get(q.hand).unwrap_or(&q.at),
                )
            })
            .collect();
        let pinned: Vec<usize> = held.iter().map(|h| h.0).collect();
        let mut grid = SpatialHash::new(self.positions.len());
        let mut pairs = Vec::new();
        // Pairs within 1.5 thicknesses, rebuilt once some particle has
        // moved a quarter thickness (a Verlet list): no pair can close
        // to within a thickness without a rebuild first.
        let reach = 1.5 * self.thickness_m;
        let mut built_at: Vec<DVec3> = Vec::new();
        let mut prev = vec![DVec3::ZERO; self.positions.len()];
        let mut inertial = vec![DVec3::ZERO; self.positions.len()];
        let drag = (1.0 - self.damping * h).clamp(0.0, 1.0);
        // No particle moves more than a fifth of the thickness in a
        // substep, so none tunnels through another layer (Müller's cap).
        let max_speed = 0.2 * self.thickness_m / h;
        for k in 0..n {
            let s = (k + 1) as f64 / n as f64;
            prev.copy_from_slice(&self.positions);
            if self.air_density > 0.0 {
                self.air_drag(h);
            }
            for (i, x) in self.positions.iter_mut().enumerate() {
                if self.inv_mass[i] > 0.0 {
                    self.velocities[i] =
                        ((self.velocities[i] + GRAVITY * h) * drag).clamp_length_max(max_speed);
                    *x += self.velocities[i] * h;
                }
            }
            for &(particle, offset, from, to) in &held {
                self.positions[particle] = from.lerp(to, s) + offset;
            }
            // what each particle brings this substep on its own (momentum,
            // gravity, a hand): all that presses layers together
            for ((m, x), p) in inertial.iter_mut().zip(&self.positions).zip(&prev) {
                *m = *x - *p;
            }
            let moved = built_at
                .iter()
                .zip(&self.positions)
                .map(|(a, b)| a.distance_squared(*b))
                .fold(0.0, f64::max);
            if built_at.is_empty() || moved > (0.25 * self.thickness_m).powi(2) {
                self.contact_pairs(&mut grid, &mut pairs, reach);
                built_at.clone_from(&self.positions);
            }
            for _ in 0..self.iterations.max(1) {
                self.solve_links(h, &pinned);
                self.solve_straights(h, &pinned);
                self.solve_self_contact(&pairs, &mut prev, &inertial, &pinned);
            }
            self.solve_ground(&mut prev, &pinned);
            for ((v, x), p) in self.velocities.iter_mut().zip(&self.positions).zip(&prev) {
                *v = ((*x - *p) / h).clamp_length_max(max_speed);
            }
        }
        self.set_bends(dt);
        for q in &mut self.pinches {
            q.at = *tips.get(q.hand).unwrap_or(&q.at);
            self.velocities[q.particle] = DVec3::ZERO;
        }
    }

    /// Air pressing on each particle's patch of cloth as it moves through
    /// still air, for `h` seconds: quadratic drag on the velocity across
    /// the patch, ½ ρ C_d A v², never more than stops it.
    fn air_drag(&mut self, h: f64) {
        let (nx, ny) = (self.nx, self.ny);
        let k = 0.5 * self.air_density * AIR_DRAG_COEFFICIENT * self.spacing * self.spacing;
        for j in 0..ny {
            for i in 0..nx {
                let m = self.index(i, j);
                if self.inv_mass[m] <= 0.0 {
                    continue;
                }
                let p = |i: usize, j: usize| self.positions[self.index(i, j)];
                let along_x = p((i + 1).min(nx - 1), j) - p(i.saturating_sub(1), j);
                let along_y = p(i, (j + 1).min(ny - 1)) - p(i, j.saturating_sub(1));
                let normal = along_x.cross(along_y).normalize_or_zero();
                // an edge particle's patch is half as large, a corner's a quarter
                let edge = |c: usize, n: usize| if c == 0 || c + 1 == n { 0.5 } else { 1.0 };
                let area = edge(i, nx) * edge(j, ny);
                let v = self.velocities[m];
                let across = v.dot(normal);
                let dv = (k * area * across * across * self.inv_mass[m] * h).min(across.abs());
                self.velocities[m] = v - normal * across.signum() * dv;
            }
        }
    }

    /// Sets the cloth's mass, keeping how it drapes: every compliant
    /// constraint softened (or stiffened) in proportion, so the same
    /// shape holds the lighter (or heavier) cloth up under gravity. A real
    /// fabric's weight then only shows where air or speed matter.
    pub fn set_mass_keeping_drape(&mut self, mass_kg: f64) {
        let n = self.positions.len() as f64;
        let old = n / self.inv_mass[0];
        let scale = old / mass_kg.max(1e-6);
        self.inv_mass
            .iter_mut()
            .for_each(|w| *w = n / mass_kg.max(1e-6));
        for l in &mut self.links {
            l.compliance *= scale;
        }
        self.straight_compliance *= scale;
    }

    /// Moves the whole cloth by `by` (m), as it is: where it really lies
    /// when it was seen `by` off.
    pub fn shift(&mut self, by: DVec3) {
        self.positions.iter_mut().for_each(|p| *p += by);
    }

    /// Sets how easily the cloth bends: the XPBD compliance (m/N) of its
    /// bending links (between particles two apart), 0.5 by default.
    /// Smaller is stiffer (felt, card), larger limper (silk); keep it
    /// positive. The weave's stretch links stay rigid and its shear links
    /// at 0.02.
    pub fn set_bending(&mut self, compliance: f64) {
        let c = compliance.max(1e-6);
        let two_apart = 1.5 * self.spacing;
        for l in &mut self.links {
            if l.compliance != 0.0 && l.flat > two_apart {
                l.compliance = c;
            }
        }
    }

    /// Makes the cloth resist bending at any radius, as felt or card do:
    /// each particle is pulled toward the line through its neighbours in
    /// its row and in its column (a discrete curvature constraint), with
    /// XPBD compliance `compliance` (m/N; smaller is stiffer). `None` makes
    /// it limp again. The links of [`Cloth::set_bending`] only keep a fold
    /// from being sharper than about two particle spacings; this is what
    /// stops a sheet from sagging or draping.
    pub fn set_stiffness(&mut self, compliance: Option<f64>) {
        self.straights.clear();
        let Some(c) = compliance else {
            return;
        };
        self.straight_compliance = c.max(1e-9);
        for j in 0..self.ny {
            for i in 0..self.nx {
                let m = self.index(i, j) as u32;
                if i > 0 && i + 1 < self.nx {
                    self.straights.push([
                        self.index(i - 1, j) as u32,
                        m,
                        self.index(i + 1, j) as u32,
                    ]);
                }
                if j > 0 && j + 1 < self.ny {
                    self.straights.push([
                        self.index(i, j - 1) as u32,
                        m,
                        self.index(i, j + 1) as u32,
                    ]);
                }
            }
        }
    }

    /// Pulls each straight triple's middle toward its ends' midpoint.
    fn solve_straights(&mut self, h: f64, pinned: &[usize]) {
        let alpha = self.straight_compliance / (h * h);
        for t in 0..self.straights.len() {
            let [a, m, b] = self.straights[t].map(|k| k as usize);
            let d = self.positions[m] - 0.5 * (self.positions[a] + self.positions[b]);
            let c = d.length();
            if c < 1e-12 {
                continue;
            }
            let (wa, wm, wb) = (
                self.weight(a, pinned),
                self.weight(m, pinned),
                self.weight(b, pinned),
            );
            // gradients: n for the middle, -n/2 for each end
            let w = wm + 0.25 * (wa + wb);
            if w == 0.0 {
                continue;
            }
            let lambda = -c / (w + alpha);
            let n = d / c;
            self.positions[m] += n * (lambda * wm);
            self.positions[a] -= n * (0.5 * lambda * wa);
            self.positions[b] -= n * (0.5 * lambda * wb);
        }
    }

    /// Plastic bending: each soft link's rest length creeps toward its
    /// length, between a thickness (folded flat) and its flat length;
    /// quickly on the table, slowly in the air.
    fn set_bends(&mut self, dt: f64) {
        if !self.bend_set_s.is_finite() || self.bend_set_s <= 0.0 {
            return;
        }
        let rate = 1.0 - (-dt / self.bend_set_s).exp();
        let air = 1.0 - (-dt / self.bend_set_air_s.max(self.bend_set_s)).exp();
        let lo = self.thickness_m;
        let top = self.ground_z + SET_BAND_M;
        for l in &mut self.links {
            if l.compliance == 0.0 {
                continue;
            }
            let (pa, pb) = (self.positions[l.a as usize], self.positions[l.b as usize]);
            let len = pa.distance(pb);
            let r = if pa.z < top && pb.z < top { rate } else { air };
            l.rest = (l.rest + (len - l.rest) * r).clamp(lo.min(l.flat), l.flat);
        }
    }

    fn weight(&self, i: usize, pinned: &[usize]) -> f64 {
        if pinned.contains(&i) {
            0.0
        } else {
            self.inv_mass[i]
        }
    }

    fn solve_links(&mut self, h: f64, pinned: &[usize]) {
        let h2 = h * h;
        for l in 0..self.links.len() {
            let Link {
                a,
                b,
                rest,
                compliance,
                ..
            } = self.links[l];
            let (a, b) = (a as usize, b as usize);
            let (wa, wb) = (self.weight(a, pinned), self.weight(b, pinned));
            let w = wa + wb;
            if w == 0.0 {
                continue;
            }
            let d = self.positions[a] - self.positions[b];
            let len = d.length();
            if len < 1e-12 {
                continue;
            }
            let c = len - rest;
            let lambda = -c / (w + compliance / h2);
            let g = d / len;
            self.positions[a] += g * (lambda * wa);
            self.positions[b] -= g * (lambda * wb);
        }
    }

    /// Pairs of particles within `reach` that may come closer than they
    /// should: a thickness apart, or their rest distance if smaller.
    fn contact_pairs(&self, grid: &mut SpatialHash, pairs: &mut Vec<(u32, u32, f64)>, reach: f64) {
        let t = self.thickness_m;
        pairs.clear();
        grid.build(&self.positions, reach);
        let mut near = Vec::new();
        for a in 0..self.positions.len() {
            grid.query(self.positions[a], reach, &mut near);
            for &b in &near {
                if b <= a {
                    continue;
                }
                if self.positions[a].distance_squared(self.positions[b]) >= reach * reach {
                    continue;
                }
                let (di, dj) = (
                    (a % self.nx).abs_diff(b % self.nx),
                    (a / self.nx).abs_diff(b / self.nx),
                );
                // next-door neighbours are held apart by their stretch link
                if di + dj <= 1 {
                    continue;
                }
                let rest = self.spacing * (di as f64).hypot(dj as f64);
                pairs.push((a as u32, b as u32, t.min(rest)));
            }
        }
    }

    /// Keeps the `pairs` apart, with friction between the layers: as much
    /// as the layers press together of themselves (`inertial`, each
    /// particle's motion this substep before any constraint), so the
    /// cloth's own tension, pulling one layer into another, does not hold
    /// it where it is.
    fn solve_self_contact(
        &mut self,
        pairs: &[(u32, u32, f64)],
        prev: &mut [DVec3],
        inertial: &[DVec3],
        pinned: &[usize],
    ) {
        for &(a, b, min) in pairs {
            let (a, b) = (a as usize, b as usize);
            {
                let d = self.positions[a] - self.positions[b];
                let len = d.length();
                if len >= min || len < 1e-12 {
                    continue;
                }
                let (wa, wb) = (self.weight(a, pinned), self.weight(b, pinned));
                let w = wa + wb;
                if w == 0.0 {
                    continue;
                }
                let g = d / len;
                let push = min - len;
                // Only the part of the push that undoes this substep's
                // approach may become velocity; the rest (overlap that was
                // already there, or that a pinched particle forced) is
                // removed without launching anything.
                let rel = (self.positions[a] - prev[a]) - (self.positions[b] - prev[b]);
                let excess = (push - (-rel.dot(g)).max(0.0)).max(0.0);
                self.positions[a] += g * (push * wa / w);
                self.positions[b] -= g * (push * wb / w);
                prev[a] += g * (excess * wa / w);
                prev[b] -= g * (excess * wb / w);
                // Friction: cut the layers' relative sliding by what the
                // contact can hold.
                let slide = (self.positions[a] - prev[a]) - (self.positions[b] - prev[b]);
                let tangential = slide - g * slide.dot(g);
                let tl = tangential.length();
                if tl > 1e-12 {
                    let pressed = (-(inertial[a] - inertial[b]).dot(g)).clamp(0.0, push);
                    let cut = tangential * (self.friction * pressed / tl).min(1.0);
                    self.positions[a] -= cut * (wa / w);
                    self.positions[b] += cut * (wb / w);
                }
            }
        }
    }

    fn solve_ground(&mut self, prev: &mut [DVec3], pinned: &[usize]) {
        let floor = self.ground_z + 0.5 * self.thickness_m;
        for (i, (x, p)) in self.positions.iter_mut().zip(prev.iter_mut()).enumerate() {
            if x.z >= floor {
                continue;
            }
            let depth = floor - x.z;
            x.z = floor;
            // A particle that self-contact pressed into the table comes
            // back up to it, but is not launched off it.
            p.z = p.z.max(floor);
            if pinned.contains(&i) {
                continue;
            }
            let mut slide = *x - *p;
            slide.z = 0.0;
            let sl = slide.length();
            if sl > 1e-12 {
                *x -= slide * (self.friction * depth / sl).min(1.0);
            }
        }
    }

    /// The largest ratio of a stretch link's length to its rest length.
    #[must_use]
    pub fn max_stretch(&self) -> f64 {
        self.links
            .iter()
            .filter(|l| l.compliance == 0.0)
            .map(|l| self.positions[l.a as usize].distance(self.positions[l.b as usize]) / l.rest)
            .fold(0.0, f64::max)
    }

    /// Lowest particle height, m.
    #[must_use]
    pub fn min_z(&self) -> f64 {
        self.positions
            .iter()
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min)
    }

    /// Mean particle speed, m/s: near zero once the cloth has settled.
    #[must_use]
    pub fn mean_speed(&self) -> f64 {
        self.velocities.iter().map(|v| v.length()).sum::<f64>() / self.velocities.len() as f64
    }

    /// Fraction of the flat cloth's area the cloth now covers on the
    /// table, from its outline in a raster a quarter of the spacing fine: 1 lying flat, about one
    /// half folded in two, less crumpled.
    #[must_use]
    pub fn coverage(&self) -> f64 {
        // a quarter of the spacing, offset so that no cell centre sits on
        // the edge of a flat cloth: a flat cloth counts exactly 1
        let cell = 0.25 * self.spacing;
        let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        for p in &self.positions {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        lo -= DVec3::splat(0.37 * cell);
        let w = ((hi.x - lo.x) / cell).ceil() as usize + 1;
        let h = ((hi.y - lo.y) / cell).ceil() as usize + 1;
        let mut covered = vec![false; w * h];
        for t in self.triangles() {
            let [a, b, c] = t.map(|i| self.positions[i as usize]);
            let (x0, x1) = (a.x.min(b.x).min(c.x), a.x.max(b.x).max(c.x));
            let (y0, y1) = (a.y.min(b.y).min(c.y), a.y.max(b.y).max(c.y));
            let (i0, i1) = (((x0 - lo.x) / cell) as usize, ((x1 - lo.x) / cell) as usize);
            let (j0, j1) = (((y0 - lo.y) / cell) as usize, ((y1 - lo.y) / cell) as usize);
            for j in j0..=j1.min(h - 1) {
                for i in i0..=i1.min(w - 1) {
                    let p = DVec3::new(
                        lo.x + (i as f64 + 0.5) * cell,
                        lo.y + (j as f64 + 0.5) * cell,
                        0.0,
                    );
                    if inside_xy(p, a, b, c) {
                        covered[j * w + i] = true;
                    }
                }
            }
        }
        let area = covered.iter().filter(|&&c| c).count() as f64 * cell * cell;
        let flat = self.spacing * self.spacing * ((self.nx - 1) * (self.ny - 1)) as f64;
        area / flat
    }
}

/// One pinch-and-place move: pinch `particle` (at `pick`) and lay it at
/// `place`, carried over an arc `lift` high.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ClothMove {
    /// The particle the fingertips will catch there.
    pub particle: usize,
    /// Where the fingertips close, m.
    pub pick: DVec3,
    /// Where they open again, m.
    pub place: DVec3,
    /// Height of the arc, m.
    pub lift: f64,
}

/// How far apart a gripper's jaws are as they close on cloth (m): the
/// Franka Hand opened to pinch ([`Cloth::between_jaws`]).
pub const JAWS_OPEN_M: f64 = 0.03;
/// How wide each finger's pad is (m), across the closing direction.
pub const PAD_WIDTH_M: f64 = 0.02;
/// How far up from the fingertips the pads reach (m).
pub const PAD_HEIGHT_M: f64 = 0.02;

/// The fastest a [`ClothMove::arc`] carries the fingertips (m/s): within
/// the 0.25 m/s that ISO 10218-1 allows a robot working beside people.
pub const CARRY_TIP_SPEED: f64 = 0.24;

/// How far past its flat place a stretching pull lays a particle (m).
const OVERSHOOT_M: f64 = 0.02;

impl ClothMove {
    /// A low pull: an arc as high as a quarter of the distance, at least
    /// 6 cm. (Carried no faster than [`CARRY_TIP_SPEED`], a higher arc
    /// lets the cloth swing and land less as the look-ahead predicts.)
    #[must_use]
    pub fn pull(particle: usize, pick: DVec3, place: DVec3) -> Self {
        let span = (place - pick).truncate().length();
        Self {
            particle,
            pick,
            place,
            lift: (0.25 * span).max(0.06),
        }
    }

    /// The direction the jaws close in for this move: across the way it
    /// carries the cloth (horizontal).
    #[must_use]
    pub fn closing(&self) -> DVec3 {
        DVec3::Z
            .cross(self.place - self.pick)
            .with_z(0.0)
            .normalize_or(DVec3::X)
    }

    /// The fingertips' path for this move at `fps` points a second: over
    /// the arc at 15 cm/s of travel (at least 1.5 s), eased at both ends,
    /// and slower where that would take the fingertips past
    /// [`CARRY_TIP_SPEED`] at the arc's fastest.
    #[must_use]
    pub fn arc(&self, fps: f64) -> Vec<DVec3> {
        use std::f64::consts::PI;
        let ease = |s: f64| 0.5 - 0.5 * (PI * s).cos();
        let span = (self.place - self.pick).truncate().length();
        // the eased arc is fastest at most pi/2 times its mean rate, over a
        // tangent at most sqrt(span^2 + (pi lift)^2) long
        let lift = self.lift;
        let peak = PI / 2.0 * span.hypot(PI * lift) / CARRY_TIP_SPEED;
        let n = ((span / 0.15).max(1.5).max(peak) * fps).ceil() as usize;
        (1..=n)
            .map(|i| {
                let s = ease(i as f64 / n as f64);
                self.pick.lerp(self.place, s) + DVec3::Z * self.lift * (PI * s).sin()
            })
            .collect()
    }
}

/// What a gripper does at a frame of a [`TwoHandScript`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HandEvent {
    /// Gripper `hand` closes on `particle` where it is.
    Grasp {
        /// Which gripper.
        hand: usize,
        /// The particle caught.
        particle: usize,
    },
    /// Gripper `hand` opens.
    Release {
        /// Which gripper.
        hand: usize,
    },
}

/// Two grippers' fingertip paths, with when each closes on which particle
/// and when it opens: what [`Cloth::hang_and_lay`] worked out by
/// simulating, to be played on the cloth (and, by two arms, in the world).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TwoHandScript {
    /// Frames a second.
    pub fps: f64,
    /// Both fingertips at each frame, m.
    pub tips: Vec<[DVec3; 2]>,
    /// `(frame, event)`, applied just before that frame is stepped.
    pub events: Vec<(usize, HandEvent)>,
    /// `(first frame, what happens)` of each phase.
    pub phases: Vec<(usize, String)>,
    /// How long each frame lasts (s) where it is not `1 / fps`: a script
    /// slowed where the arms need more time (frames past its end last
    /// `1 / fps`).
    pub frame_dt: Vec<f64>,
    /// `(frame, hand, [closing, pointing])`: how a hand's jaws were turned
    /// when it closed at that frame (the axis they close along, the way
    /// the fingers point). A hand closing with its jaws given holds what
    /// lies between its pads ([`Cloth::grasp_patch_at`]); without, the
    /// particle alone.
    #[serde(default)]
    pub jaws: Vec<(usize, usize, [DVec3; 2])>,
    /// `(frame, hand)`: a hand closing at that frame on the free edge of
    /// the top layer alone, a finger slid under it, whether or not its
    /// jaws are given ([`Cloth::flip_fold`]).
    #[serde(default)]
    pub edge: Vec<(usize, usize)>,
}

impl TwoHandScript {
    /// Applies the events falling on `frame` to `cloth`, then steps it to
    /// the frame's fingertips.
    pub fn step(&self, cloth: &mut Cloth, frame: usize) {
        for (_, e) in self.events.iter().filter(|(f, _)| *f == frame) {
            match *e {
                HandEvent::Grasp { hand, particle } => {
                    // the fingertips where the last frame left them
                    let tip = self.tips[frame.saturating_sub(1).min(self.tips.len() - 1)][hand];
                    let jaws = self.jaws.iter().find(|j| j.0 == frame && j.1 == hand);
                    let jaws = jaws.filter(|_| !self.edge.contains(&(frame, hand)));
                    match jaws {
                        Some(&(_, _, [closing, pointing])) => {
                            cloth.grasp_patch_at(hand, particle, tip, closing, pointing);
                        }
                        None => {
                            cloth.grasp_particle_at(hand, particle, tip);
                        }
                    }
                }
                HandEvent::Release { hand } => cloth.release_hand(hand),
            }
        }
        if let Some(t) = self.tips.get(frame) {
            cloth.step_hands(self.dt(frame), t);
        }
    }

    /// How long `frame` lasts, s.
    #[must_use]
    pub fn dt(&self, frame: usize) -> f64 {
        self.frame_dt.get(frame).copied().unwrap_or(1.0 / self.fps)
    }

    /// When each frame ends, s from the start.
    #[must_use]
    pub fn frame_ends(&self) -> Vec<f64> {
        (0..self.tips.len())
            .scan(0.0, |t, f| {
                *t += self.dt(f);
                Some(*t)
            })
            .collect()
    }

    /// Plays the whole script on `cloth`.
    pub fn play(&self, cloth: &mut Cloth) {
        for f in 0..self.tips.len() {
            self.step(cloth, f);
        }
    }

    /// How long it takes, s.
    #[must_use]
    pub fn duration(&self) -> f64 {
        (0..self.tips.len()).map(|f| self.dt(f)).sum()
    }
}

/// Builds a [`TwoHandScript`] while simulating it, so each step can look
/// at the cloth as it is (closed loop, as a camera would).
#[derive(Clone)]
struct Recorder<'a> {
    cloth: Cloth,
    script: TwoHandScript,
    tips: [DVec3; 2],
    /// The least time a move between two pairs of fingertips takes.
    min_secs: &'a dyn Fn([DVec3; 2], [DVec3; 2]) -> f64,
}

impl Recorder<'_> {
    /// `secs`, or longer if the move from `from` to `to` needs it.
    fn paced(&self, from: [DVec3; 2], to: [DVec3; 2], secs: f64) -> f64 {
        secs.max((self.min_secs)(from, to))
    }

    fn frames(&self, secs: f64) -> usize {
        (secs * self.script.fps).ceil().max(1.0) as usize
    }

    fn push(&mut self, tips: [DVec3; 2]) {
        let f = self.script.tips.len();
        self.script.tips.push(tips);
        self.script.step(&mut self.cloth, f);
        self.tips = tips;
    }

    fn phase(&mut self, what: &str) {
        self.script
            .phases
            .push((self.script.tips.len(), what.to_owned()));
    }

    /// Both fingertips to `to`, eased, over `secs`.
    fn go(&mut self, to: [DVec3; 2], secs: f64) {
        let from = self.tips;
        let n = self.frames(self.paced(from, to, secs));
        for i in 1..=n {
            let s = ease(i as f64 / n as f64);
            self.push([from[0].lerp(to[0], s), from[1].lerp(to[1], s)]);
        }
    }

    /// Fingertip `hand` closes in on particle `k` where it is each frame
    /// (visual servoing), the other staying put, over `secs`.
    fn servo(&mut self, hand: usize, k: usize, secs: f64) {
        let from = self.tips[hand];
        let mut to = self.tips;
        to[hand] = self.cloth.positions[k];
        let n = self.frames(self.paced(self.tips, to, secs));
        for i in 1..=n {
            let mut t = self.tips;
            t[hand] = from.lerp(self.cloth.positions[k], ease(i as f64 / n as f64));
            self.push(t);
        }
    }

    /// Fingertip `hand` closes in on particle `k` from `side` of it: to
    /// the particle's height first (where it is), then level to `side` off
    /// it, then onto it, all servoed on where the particle is.
    fn approach(&mut self, hand: usize, k: usize, side: DVec3, secs: f64) {
        let from = self.tips[hand];
        let mut to = self.tips;
        to[hand] = DVec3::new(from.x, from.y, self.cloth.positions[k].z + side.z);
        let n = self.frames(self.paced(self.tips, to, 0.35 * secs));
        for i in 1..=n {
            let mut t = self.tips;
            let z = self.cloth.positions[k].z + side.z;
            t[hand] = from.lerp(DVec3::new(from.x, from.y, z), ease(i as f64 / n as f64));
            self.push(t);
        }
        let from = self.tips[hand];
        let mut to = self.tips;
        to[hand] = self.cloth.positions[k] + side;
        let n = self.frames(self.paced(self.tips, to, 0.35 * secs));
        for i in 1..=n {
            let mut t = self.tips;
            t[hand] = from.lerp(self.cloth.positions[k] + side, ease(i as f64 / n as f64));
            self.push(t);
        }
        self.servo(hand, k, 0.3 * secs);
    }

    fn event(&mut self, e: HandEvent) {
        let f = self.script.tips.len();
        self.script.events.push((f, e));
        match e {
            HandEvent::Grasp { hand, particle } => {
                self.cloth
                    .grasp_particle_at(hand, particle, self.tips[hand]);
            }
            HandEvent::Release { hand } => self.cloth.release_hand(hand),
        }
    }
}

/// The shortest edge (m) the two hands hold up between them.
const HANDS_APART_M: f64 = 0.15;

/// How far off a particle a gripper comes in from its own side (m).
const HAND_CLEAR_M: f64 = 0.1;
/// How high (m) over the table two hands let go of a laid edge
/// ([`Cloth::hang_and_lay`]): of ten ways tried on 19 crumples (up 0 to
/// 9 cm, drawn out −3 to 6 cm), the first two ways left them flattest
/// so, 83% on average against 73% laid onto the table.
const LAY_RELEASE_M: f64 = 0.06;
/// How far (m) two hands draw a laid edge out, away from the rest of the
/// cloth, before they let go of it ([`LAY_RELEASE_M`]).
const LAY_DRAW_M: f64 = 0.03;

fn ease(s: f64) -> f64 {
    0.5 - 0.5 * (std::f64::consts::PI * s.clamp(0.0, 1.0)).cos()
}

impl Cloth {
    /// The two-handed way to spread a crumpled cloth: gripper 0 lifts it
    /// by its highest point and lets it hang; gripper 1 catches the lowest
    /// point of what hangs (a hanging cloth's lowest point is a corner or
    /// near one) and gripper 0 lets go; gripper 0 catches a corner next to
    /// the one now held; the two hold that edge apart so the cloth hangs
    /// as a curtain, which they lay on the table drawing back, like a
    /// tablecloth.
    ///
    /// The two grippers belong to arms facing each other across x: gripper
    /// 0 works from the `side` of x (−1: from −x), gripper 1 from the
    /// other; each comes in on a hanging point from its own side, the two
    /// hold the cloth apart along x, and the edge is laid along x with
    /// each gripper at its own end where the flat cloth then fits `keep`
    /// (else across).
    ///
    /// Of the two corners beside the hanging one, the hands only hold up
    /// an edge at least 15 cm long between them (a scarf by its long
    /// edge).
    ///
    /// The second catch goes for a corner by the grid's own numbering: it
    /// stands for a corner detector the real thing would need. The flat
    /// place is the nearest that fits `keep` (the arms' reach) around the
    /// cloth's centre. `tips` are where the fingertips start. Returns the
    /// script and the cloth as it leaves it, or `None` if no flat place
    /// fits `keep`.
    #[must_use]
    pub fn hang_and_lay(
        &self,
        keep: impl Fn(DVec3) -> bool,
        tips: [DVec3; 2],
        side: f64,
    ) -> Option<(TwoHandScript, Cloth)> {
        self.hang_and_lay_timed(keep, tips, side, &|_, _| 0.0)
    }

    /// [`Cloth::hang_and_lay`] at the pace the arms can keep: each move
    /// of both fingertips from `from` to `to` (eased, from rest to rest)
    /// lasts at least `min_secs(from, to)` (s). The cloth is simulated
    /// moving at that pace, so what is planned is what the arms can play.
    #[must_use]
    pub fn hang_and_lay_timed(
        &self,
        keep: impl Fn(DVec3) -> bool,
        tips: [DVec3; 2],
        side: f64,
        min_secs: &dyn Fn([DVec3; 2], [DVec3; 2]) -> f64,
    ) -> Option<(TwoHandScript, Cloth)> {
        self.hang_and_lay_held(keep, tips, side, min_secs, false)
    }

    /// [`Cloth::hang_and_lay_timed`], the cloth held up over where it
    /// lay or, `between` the hands, midway between where they start.
    /// Held over a cloth lying on one arm's side, the other arm catches
    /// so near its own base that its hand points down and its wrist comes
    /// up into the holding hand; held between them, the catches keep
    /// apart.
    #[must_use]
    pub fn hang_and_lay_held(
        &self,
        keep: impl Fn(DVec3) -> bool,
        tips: [DVec3; 2],
        side: f64,
        min_secs: &dyn Fn([DVec3; 2], [DVec3; 2]) -> f64,
        between: bool,
    ) -> Option<(TwoHandScript, Cloth)> {
        let s0 = if side < 0.0 { -1.0 } else { 1.0 };
        let mut r = Recorder {
            cloth: self.clone(),
            script: TwoHandScript {
                fps: ROLLOUT_FPS,
                tips: Vec::new(),
                events: Vec::new(),
                phases: Vec::new(),
                frame_dt: Vec::new(),
                jaws: Vec::new(),
                edge: Vec::new(),
            },
            tips,
            min_secs,
        };
        r.cloth.release();
        let n = self.positions.len();
        let flat = |k: usize| {
            DVec2::new(
                (k % self.nx) as f64 * self.spacing,
                (k / self.nx) as f64 * self.spacing,
            )
        };
        let reach = |k: usize| {
            (0..n)
                .map(|j| flat(j).distance(flat(k)))
                .fold(0.0, f64::max)
        };
        let centre = self.positions.iter().copied().sum::<DVec3>() / n as f64;
        let highest =
            |c: &Cloth| (0..n).max_by(|&a, &b| c.positions[a].z.total_cmp(&c.positions[b].z));
        let lowest =
            |c: &Cloth| (0..n).min_by(|&a, &b| c.positions[a].z.total_cmp(&c.positions[b].z));

        // 1. lift by the highest point and let it hang
        r.phase("catch the highest point");
        let top = highest(&r.cloth)?;
        let above = r.cloth.positions[top] + DVec3::Z * 0.08;
        let to = [above, r.tips[1]];
        let secs = (r.tips[0].distance(above) / 0.3).max(0.8);
        r.go(to, secs);
        r.servo(0, top, 0.5);
        r.event(HandEvent::Grasp {
            hand: 0,
            particle: top,
        });
        r.phase("lift it and let it hang");
        let z = (reach(top) + 0.2).min(0.7);
        let mid = if between {
            0.5 * (tips[0].x + tips[1].x)
        } else {
            centre.x
        };
        let hold = DVec3::new(mid + s0 * 0.08, centre.y, z);
        r.go([hold, r.tips[1]], 1.5);
        r.go([hold, r.tips[1]], 1.0);

        // 2. the other hand takes the lowest point, from its own side;
        // the two hold it apart along x, and the first lets go
        r.phase("catch the lowest point");
        let low = lowest(&r.cloth)?;
        r.approach(1, low, DVec3::X * (-s0 * HAND_CLEAR_M), 1.6);
        r.event(HandEvent::Grasp {
            hand: 1,
            particle: low,
        });
        r.phase("hang it from there");
        // apart, but not further than the cloth between them reaches
        let apart = (0.9 * flat(top).distance(flat(low))).min(0.22);
        let beside = hold - DVec3::X * (s0 * apart);
        r.go([hold, beside], 1.2);
        r.event(HandEvent::Release { hand: 0 });
        let za = (reach(low) + 0.2).min(0.7);
        let hold1 = DVec3::new(mid - s0 * 0.05, centre.y, za);
        r.go([hold + DVec3::X * (s0 * 0.1), hold1], 1.2);

        // 3. the first hand takes a corner next to the one hanging
        r.phase("catch a corner beside it");
        let (x, y) = (self.nx - 1, self.ny - 1);
        let (ia, ja) = (low % self.nx, low / self.nx);
        let ci = if ia * 2 < x { 0 } else { x };
        let cj = if ja * 2 < y { 0 } else { y };
        let beside = [self.index(x - ci, cj), self.index(ci, y - cj)];
        // look ahead: finish with each, keep the flatter
        let mut best: Option<Recorder> = None;
        for b in beside.into_iter().filter(|&k| k != low) {
            let mut r = r.clone();
            if self.finish_lay(&mut r, &keep, low, b, s0).is_none() {
                continue;
            }
            if best
                .as_ref()
                .is_none_or(|q| r.cloth.coverage() > q.cloth.coverage())
            {
                best = Some(r);
            }
        }
        best.map(|r| (r.script, r.cloth))
    }

    /// Turns back a fold along an edge, with two hands: finds the edge
    /// lying folded back over the cloth (its particles on top of another
    /// layer, nearer the opposite edge than the flat cloth has them), each
    /// hand slides a finger under that free edge at a point of it (the
    /// most folded, and the most folded at least a quarter of a metre or
    /// half the edge away), and both carry the edge over the fold in a
    /// half circle to where the flat cloth has it, beyond the opposite
    /// edge as it lies, and let go just above the table.
    ///
    /// Gripper 0 takes the point on the `side` of x (the other, where
    /// `swap`). Returns the script
    /// and the cloth as it leaves it, or `None` if no edge lies folded
    /// back by 3 cm or more, or a place does not fit `keep`.
    #[must_use]
    pub fn flip_fold(
        &self,
        keep: impl Fn(DVec3) -> bool,
        tips: [DVec3; 2],
        side: f64,
        min_secs: &dyn Fn([DVec3; 2], [DVec3; 2]) -> f64,
        swap: bool,
    ) -> Option<(TwoHandScript, Cloth)> {
        const FOLDED_M: f64 = 0.03;
        let (nx, ny) = (self.nx, self.ny);
        let top = |k: usize| self.positions[k].z > self.ground_z + self.thickness_m;
        // each edge as (edge particle, opposite particle) pairs, and how
        // far apart the flat cloth has them
        let edges: [(Vec<(usize, usize)>, f64); 4] = [
            (
                (0..ny)
                    .map(|j| (self.index(0, j), self.index(nx - 1, j)))
                    .collect(),
                (nx - 1) as f64,
            ),
            (
                (0..ny)
                    .map(|j| (self.index(nx - 1, j), self.index(0, j)))
                    .collect(),
                (nx - 1) as f64,
            ),
            (
                (0..nx)
                    .map(|i| (self.index(i, 0), self.index(i, ny - 1)))
                    .collect(),
                (ny - 1) as f64,
            ),
            (
                (0..nx)
                    .map(|i| (self.index(i, ny - 1), self.index(i, 0)))
                    .collect(),
                (ny - 1) as f64,
            ),
        ];
        let folded = |e: usize, o: usize, w: f64| {
            let d = (self.positions[e] - self.positions[o]).truncate().length();
            if top(e) && w - d >= FOLDED_M {
                w - d
            } else {
                0.0
            }
        };
        let (pairs, w) = edges
            .into_iter()
            .map(|(p, n)| (p, n * self.spacing))
            .max_by(|a, b| {
                let sum = |(p, w): &(Vec<(usize, usize)>, f64)| {
                    p.iter().map(|&(e, o)| folded(e, o, *w)).sum::<f64>()
                };
                sum(a).total_cmp(&sum(b))
            })?;
        let score: Vec<f64> = pairs.iter().map(|&(e, o)| folded(e, o, w)).collect();
        let first = (0..pairs.len()).max_by(|&a, &b| score[a].total_cmp(&score[b]))?;
        if score[first] <= 0.0 {
            return None;
        }
        let len = (pairs.len() - 1) as f64 * self.spacing;
        let apart = ((0.25f64).min(0.5 * len) / self.spacing).round() as usize;
        let second = (0..pairs.len())
            .filter(|&k| k.abs_diff(first) >= apart)
            .max_by(|&a, &b| {
                score[a]
                    .total_cmp(&score[b])
                    .then(b.abs_diff(first).cmp(&a.abs_diff(first)).reverse())
            })?;
        // where each goes: across the opposite edge as it lies, as far
        // from it as the flat cloth has the two
        let floor = self.ground_z + 0.5 * self.thickness_m;
        let to = |k: usize| -> Option<DVec3> {
            let (e, o) = pairs[k];
            let u = (self.positions[e] - self.positions[o])
                .truncate()
                .try_normalize()?;
            let p = self.positions[o].truncate() + u * w;
            let p = DVec3::new(p.x, p.y, floor + 0.01);
            keep(p).then_some(p)
        };
        let s0 = if side < 0.0 { -1.0 } else { 1.0 };
        let mut pick = [first, second];
        if ((self.positions[pairs[pick[0]].0].x - self.positions[pairs[pick[1]].0].x) * s0 < 0.0)
            != swap
        {
            pick.swap(0, 1);
        }
        let parts = pick.map(|k| pairs[k].0);
        let places = [to(pick[0])?, to(pick[1])?];
        let mut r = Recorder {
            cloth: self.clone(),
            script: TwoHandScript {
                fps: ROLLOUT_FPS,
                tips: Vec::new(),
                events: Vec::new(),
                phases: Vec::new(),
                frame_dt: Vec::new(),
                jaws: Vec::new(),
                edge: Vec::new(),
            },
            tips,
            min_secs,
        };
        r.cloth.release();
        r.phase("catch the folded edge");
        let above = parts.map(|k| r.cloth.positions[k] + DVec3::Z * 0.08);
        let secs = (0..2)
            .map(|h| r.tips[h].distance(above[h]) / 0.3)
            .fold(0.8, f64::max);
        r.go(above, secs);
        let from = r.tips;
        let n = r.frames(r.paced(from, parts.map(|k| r.cloth.positions[k]), 0.8));
        for i in 1..=n {
            let s = ease(i as f64 / n as f64);
            let t = [0, 1].map(|h| from[h].lerp(r.cloth.positions[parts[h]], s));
            r.push(t);
        }
        for (h, &particle) in parts.iter().enumerate() {
            r.script.edge.push((r.script.tips.len(), h));
            r.event(HandEvent::Grasp { hand: h, particle });
        }
        // over the fold in a half circle, at the pace the arms can keep
        r.phase("turn the fold over");
        let start = r.tips;
        let arc = |s: f64| -> [DVec3; 2] {
            [0, 1].map(|h| {
                let m = 0.5 * (start[h] + places[h]);
                let rad = 0.5 * start[h].distance(places[h]);
                let a = std::f64::consts::PI * s;
                m + (start[h] - m) * a.cos() + DVec3::Z * ((rad + 0.02) * a.sin())
            })
        };
        let secs = (0..24)
            .map(|i| r.paced(arc(i as f64 / 24.0), arc((i + 1) as f64 / 24.0), 0.0))
            .sum::<f64>()
            .max(2.0);
        let n = r.frames(secs);
        for i in 1..=n {
            r.push(arc(ease(i as f64 / n as f64)));
        }
        r.phase("let go");
        r.event(HandEvent::Release { hand: 0 });
        r.event(HandEvent::Release { hand: 1 });
        let up = r.tips.map(|t| t + DVec3::Z * 0.08);
        r.go(up, 0.8);
        Some((r.script, r.cloth))
    }

    /// Steps 3 to 5 of [`Cloth::hang_and_lay`]: gripper 0 (from the `s0`
    /// side) catches corner `b` of the cloth hanging from `low`, and the
    /// two lay it.
    fn finish_lay(
        &self,
        r: &mut Recorder,
        keep: &impl Fn(DVec3) -> bool,
        low: usize,
        b: usize,
        s0: f64,
    ) -> Option<()> {
        let n = self.positions.len();
        let flat = |k: usize| {
            DVec2::new(
                (k % self.nx) as f64 * self.spacing,
                (k / self.nx) as f64 * self.spacing,
            )
        };
        let centre = self.positions.iter().copied().sum::<DVec3>() / n as f64;
        r.approach(0, b, DVec3::X * (s0 * HAND_CLEAR_M), 1.8);
        r.event(HandEvent::Grasp {
            hand: 0,
            particle: b,
        });

        // 4. where it goes flat: the held edge nearest, the rest beyond;
        // the edge along x, each arm at its own end, if that fits in
        // `keep`, else across
        let (fa, fb) = (flat(low), flat(b));
        let along = (fb - fa).normalize_or_zero();
        let perp = DVec2::new(-along.y, along.x);
        let width = fa.distance(fb);
        if width < HANDS_APART_M {
            // two hands cannot hold so short an edge apart
            return None;
        }
        let depth = (0..n)
            .map(|k| (flat(k) - fa).dot(perp).abs())
            .fold(0.0, f64::max);
        let floor = self.ground_z + 0.5 * self.thickness_m;
        let across = if r.cloth.positions[b].y >= r.cloth.positions[low].y {
            DVec3::Y
        } else {
            -DVec3::Y
        };
        let mut offsets: Vec<DVec2> = (-20..=20)
            .flat_map(|i| (-20..=20).map(move |j| DVec2::new(f64::from(i), f64::from(j)) * 0.025))
            .collect();
        offsets.sort_by(|p, q| p.length().total_cmp(&q.length()));
        // (edge, depth) directions: b goes to the edge end, the rest of
        // the sheet toward the depth side
        let (o, edge, deep) = [(DVec3::X * s0, DVec3::Y), (across, DVec3::X)]
            .into_iter()
            .find_map(|(edge, deep)| {
                let place = |o: DVec3, k: usize| {
                    let d = flat(k) - fa;
                    o + edge * (d.dot(along) - 0.5 * width)
                        + deep * (d.dot(perp).abs() - 0.5 * depth)
                };
                // where the hands let go of the edge fits too, if anywhere
                // it does ([`LAY_RELEASE_M`])
                let release = |o: DVec3| {
                    [b, low]
                        .iter()
                        .all(|&k| keep(place(o, k) + DVec3::Z * LAY_RELEASE_M - deep * LAY_DRAW_M))
                };
                let fits = |o: &DVec3| (0..n).all(|k| keep(place(*o, k)));
                let at = |d: &DVec2| DVec3::new(centre.x + d.x, centre.y + d.y, floor);
                offsets
                    .iter()
                    .map(at)
                    .find(|o| fits(o) && release(*o))
                    .or_else(|| offsets.iter().map(at).find(fits))
                    .map(|o| (o, edge, deep))
            })?;
        let place = |k: usize| {
            let d = flat(k) - fa;
            o + edge * (d.dot(along) - 0.5 * width) + deep * (d.dot(perp).abs() - 0.5 * depth)
        };
        let places = [place(b), place(low)].map(|p| p + DVec3::Z * 0.002);

        // 5. hold it up as a curtain over the far side, and lay it
        r.phase("hold it up as a curtain");
        let up = deep * depth + DVec3::Z * (depth + 0.04);
        let curtain = places.map(|p| p + up);
        r.go(curtain, 1.5);
        r.go(curtain, 0.8);
        r.phase("lay it on the table");
        // pads hold a caught corner upright as it hung: laid onto the
        // table, the edge between them stands and falls back over the
        // cloth; let go of above the table, drawn out away from the rest,
        // it falls out flat
        let laid = places.map(|p| p + DVec3::Z * LAY_RELEASE_M - deep * LAY_DRAW_M);
        let places = if laid.iter().all(|&p| keep(p)) {
            laid
        } else {
            places
        };
        r.go(places, (depth / 0.15).max(1.5));
        r.event(HandEvent::Release { hand: 0 });
        r.event(HandEvent::Release { hand: 1 });
        r.phase("let go");
        r.go(places.map(|p| p + DVec3::Z * 0.1), 0.6);
        r.go(r.tips, ROLLOUT_SETTLE_S);
        Some(())
    }
}

/// What [`Cloth::choose_spread`] decided, and every move it tried.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpreadChoice {
    /// The move whose simulated outcome covered the most table.
    pub best: ClothMove,
    /// The cloth's coverage now.
    pub coverage_now: f64,
    /// Coverage each candidate reached in simulation, best first.
    pub tried: Vec<(ClothMove, f64)>,
}

/// Frames per second of the look-ahead rollouts.
pub const ROLLOUT_FPS: f64 = 60.0;
/// Seconds a rollout lets the cloth settle after letting go.
const ROLLOUT_SETTLE_S: f64 = 1.0;

impl Cloth {
    /// Where each particle would lie if the cloth were spread flat, in the
    /// best-fitting place and turn for how it lies now (2-D Procrustes:
    /// the centroid, and the turn that best maps the flat grid onto it).
    #[must_use]
    pub fn flat_targets(&self) -> Vec<DVec3> {
        let n = self.positions.len() as f64;
        let centre = self.positions.iter().copied().sum::<DVec3>() / n;
        let half = DVec3::new(
            0.5 * self.spacing * (self.nx - 1) as f64,
            0.5 * self.spacing * (self.ny - 1) as f64,
            0.0,
        );
        let flat = |k: usize| {
            DVec3::new(
                (k % self.nx) as f64 * self.spacing,
                (k / self.nx) as f64 * self.spacing,
                0.0,
            ) - half
        };
        let (mut dot, mut cross) = (0.0, 0.0);
        for (k, p) in self.positions.iter().enumerate() {
            let (f, d) = (flat(k), *p - centre);
            dot += f.x * d.x + f.y * d.y;
            cross += f.x * d.y - f.y * d.x;
        }
        let (sin, cos) = cross.atan2(dot).sin_cos();
        let floor = self.ground_z + 0.5 * self.thickness_m;
        (0..self.positions.len())
            .map(|k| {
                let f = flat(k);
                DVec3::new(
                    centre.x + cos * f.x - sin * f.y,
                    centre.y + sin * f.x + cos * f.y,
                    floor,
                )
            })
            .collect()
    }

    /// Candidate spreading moves: catch the top layer where a particle
    /// lies far from where the flat cloth would have it (the most
    /// displaced first, picks at least 3 cm apart), and drag the particle
    /// caught to its flat place, or 2 cm past it outward to draw wrinkles
    /// out, over a low arc. `keep` limits where a place may be (the reach
    /// of the arm, the table).
    pub fn spread_candidates(&self, keep: impl Fn(DVec3) -> bool) -> Vec<ClothMove> {
        const PULLS: usize = 6;
        let target = self.flat_targets();
        let off = |k: usize| (self.positions[k] - target[k]).truncate().length();
        let catch = |k: usize| -> Option<(usize, DVec3, DVec3)> {
            let at = self.positions[k];
            // fingers close on the top layer over that point
            let top = self
                .positions
                .iter()
                .filter(|p| (**p - at).truncate().length() < 0.012)
                .map(|p| p.z)
                .fold(at.z, f64::max);
            let q = self.pinchable(DVec3::new(at.x, at.y, top), 0.02)?;
            let place = target[q] + DVec3::Z * 0.002;
            keep(place).then(|| (q, self.positions[q] + DVec3::Z * 0.002, place))
        };
        let centre = target.iter().copied().sum::<DVec3>() / target.len() as f64;
        let mut out: Vec<ClothMove> = Vec::new();
        let mut order: Vec<usize> = (0..self.positions.len()).collect();
        order.sort_by(|&a, &b| off(b).total_cmp(&off(a)));
        for k in order {
            if out.len() >= 2 * PULLS || off(k) < 0.02 {
                break;
            }
            if out
                .iter()
                .any(|m| (m.pick - self.positions[k]).truncate().length() < 0.03)
            {
                continue;
            }
            if let Some((q, pick, place)) = catch(k) {
                if off(q) >= 0.02 && out.iter().all(|m| m.particle != q) {
                    out.push(ClothMove::pull(q, pick, place));
                    // and a pull 2 cm past it, outward, to draw wrinkles out
                    let out_dir = (place - centre).truncate().normalize_or_zero().extend(0.0);
                    let far = place + out_dir * OVERSHOOT_M;
                    if keep(far) {
                        out.push(ClothMove::pull(q, pick, far));
                    }
                }
            }
        }
        out
    }

    /// Plays `mv` on a copy of the cloth (pinch, carry, let go, settle)
    /// and returns the copy.
    #[must_use]
    pub fn rollout(&self, mv: &ClothMove) -> Cloth {
        self.rollout_along(mv, &mv.arc(ROLLOUT_FPS))
    }

    /// As [`Cloth::rollout`], the fingertips carried along `tips` (at
    /// [`ROLLOUT_FPS`] points a second) in place of [`ClothMove::arc`]: as
    /// an arm will really carry them.
    #[must_use]
    pub fn rollout_along(&self, mv: &ClothMove, tips: &[DVec3]) -> Cloth {
        let mut c = self.clone();
        c.release();
        let dt = 1.0 / ROLLOUT_FPS;
        if c.grasp_between(0, mv.pick, mv.closing()).is_none() {
            return c;
        }
        for &p in tips {
            c.step(dt, p);
        }
        c.release();
        for _ in 0..(ROLLOUT_SETTLE_S * ROLLOUT_FPS) as usize {
            c.step(dt, mv.place);
        }
        c
    }

    /// Model-predictive spreading: tries every
    /// [`Cloth::spread_candidates`] move in simulation and picks the one
    /// that leaves the most table covered. `None` if no move is predicted
    /// to cover at least one percentage point more than now (the cloth is
    /// as flat as these moves get it, or every place is out of `keep`).
    pub fn choose_spread(&self, keep: impl Fn(DVec3) -> bool) -> Option<SpreadChoice> {
        let mut tried: Vec<(ClothMove, f64)> = self
            .spread_candidates(keep)
            .into_iter()
            .map(|m| (m, self.rollout(&m).coverage()))
            .collect();
        tried.sort_by(|a, b| b.1.total_cmp(&a.1));
        let now = self.coverage();
        let &(best, predicted) = tried.first()?;
        (predicted >= now + 0.01).then_some(SpreadChoice {
            best,
            coverage_now: now,
            tried,
        })
    }
}

fn inside_xy(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> bool {
    let cross =
        |o: DVec3, u: DVec3, v: DVec3| (u.x - o.x) * (v.y - o.y) - (u.y - o.y) * (v.x - o.x);
    let (d1, d2, d3) = (cross(a, b, p), cross(b, c, p), cross(c, a, p));
    let neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    let pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    !(neg && pos)
}

/// A dense spatial hash (Teschner et al., 2003): particles sorted by the
/// hashed cell they fall in.
struct SpatialHash {
    start: Vec<usize>,
    entries: Vec<usize>,
    cell: f64,
}

impl SpatialHash {
    fn new(n: usize) -> Self {
        Self {
            start: vec![0; 2 * n + 1],
            entries: vec![0; n],
            cell: 1.0,
        }
    }

    fn key(&self, c: [i64; 3]) -> usize {
        let h = (c[0].wrapping_mul(92_837_111))
            ^ (c[1].wrapping_mul(689_287_499))
            ^ (c[2].wrapping_mul(283_923_481));
        (h.unsigned_abs() % (self.start.len() as u64 - 1)) as usize
    }

    fn cell_of(&self, p: DVec3) -> [i64; 3] {
        (p / self.cell).floor().as_i64vec3().to_array()
    }

    fn build(&mut self, points: &[DVec3], cell: f64) {
        self.cell = cell;
        self.start.fill(0);
        for p in points {
            let k = self.key(self.cell_of(*p));
            self.start[k] += 1;
        }
        let mut sum = 0;
        for s in &mut self.start {
            sum += *s;
            *s = sum;
        }
        for (i, p) in points.iter().enumerate() {
            let k = self.key(self.cell_of(*p));
            self.start[k] -= 1;
            self.entries[self.start[k]] = i;
        }
    }

    /// Particles in the cells within `radius` of `p` (a superset of those
    /// within `radius`; hash collisions add more, and can list a particle
    /// twice).
    fn query(&self, p: DVec3, radius: f64, out: &mut Vec<usize>) {
        out.clear();
        let lo = self.cell_of(p - DVec3::splat(radius));
        let hi = self.cell_of(p + DVec3::splat(radius));
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    let k = self.key([x, y, z]);
                    out.extend_from_slice(&self.entries[self.start[k]..self.start[k + 1]]);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FPS: f64 = 60.0;

    fn towel() -> Cloth {
        Cloth::new(25, 25, 0.0125, DVec3::new(0.5, 0.0, 0.0), 0.0, 0.08)
    }

    /// Moves the fingertips along `path` (one point per frame).
    fn follow(c: &mut Cloth, path: &[DVec3]) {
        for p in path {
            c.step(1.0 / FPS, *p);
        }
    }

    fn settle(c: &mut Cloth, seconds: f64) {
        let at = c.pinches.first().map_or(DVec3::ZERO, |p| p.at);
        for _ in 0..(seconds * FPS) as usize {
            c.step(1.0 / FPS, at);
        }
    }

    /// Pinch at `from`, carry over an arc to `to`, release, settle.
    fn pinch_and_place(c: &mut Cloth, from: DVec3, to: DVec3, lift: f64) {
        assert!(c.grasp(from, 0.02).is_some(), "nothing to pinch at {from}");
        let frames = 120;
        let path: Vec<DVec3> = (1..=frames)
            .map(|k| {
                let s = k as f64 / frames as f64;
                from.lerp(to, s) + DVec3::Z * lift * (std::f64::consts::PI * s).sin()
            })
            .collect();
        follow(c, &path);
        c.release();
        settle(c, 1.5);
    }

    #[test]
    fn lies_still_on_the_table() {
        let mut c = towel();
        let before = c.positions().to_vec();
        settle(&mut c, 1.0);
        let moved = c
            .positions()
            .iter()
            .zip(&before)
            .map(|(a, b)| a.distance(*b))
            .fold(0.0, f64::max);
        assert!(moved < 1e-3, "a flat cloth crept {moved} m");
        assert!(
            (c.coverage() - 1.0).abs() < 0.08,
            "coverage {}",
            c.coverage()
        );
    }

    #[test]
    fn a_diagonal_fold_lands_the_corner_and_halves_the_cloth() {
        let mut c = towel();
        let [a, _, far, _] = c.corners();
        let from = c.positions()[a];
        let to = c.positions()[far] + DVec3::Z * c.thickness_m;
        let anchor = c.positions()[far];
        pinch_and_place(&mut c, from, to, 0.12);
        let corner = c.positions()[a];
        let miss = (corner - to).truncate().length();
        assert!(miss < 0.03, "the corner landed {miss} m from its target");
        let drift = (c.positions()[far] - anchor).truncate().length();
        assert!(drift < 0.03, "the far corner was dragged {drift} m");
        assert!(c.min_z() >= -1e-6, "a particle went through the table");
        assert!(c.max_stretch() < 1.08, "stretched to {}", c.max_stretch());
        let cover = c.coverage();
        assert!(
            (0.4..0.65).contains(&cover),
            "coverage after the fold {cover}"
        );
        // The folded corner lies on the lower layer (whose particles are
        // at half a thickness), not in it: it rests in the hollow between
        // four of them.
        assert!(corner.z > 0.8 * c.thickness_m, "corner at {}", corner.z);
    }

    #[test]
    fn hanging_from_a_corner_stretches_little() {
        let mut c = towel();
        let [a, ..] = c.corners();
        let from = c.positions()[a];
        assert!(c.grasp(from, 0.02).is_some());
        let up: Vec<DVec3> = (1..=60)
            .map(|k| from + DVec3::Z * 0.4 * f64::from(k) / 60.0)
            .collect();
        follow(&mut c, &up);
        settle(&mut c, 2.0);
        assert!(c.max_stretch() < 1.12, "stretched to {}", c.max_stretch());
        assert!(c.min_z() >= -1e-6);
        // It hangs below the fingers.
        let lowest = c
            .positions()
            .iter()
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min);
        assert!(lowest < 0.4 - 0.2, "lowest point {lowest}");
    }

    #[test]
    fn a_dropped_cloth_crumples_and_settles() {
        let mut c = towel();
        let centre = c.positions()[c.index(12, 12)];
        assert!(c.grasp(centre, 0.02).is_some());
        let up: Vec<DVec3> = (1..=60)
            .map(|k| centre + DVec3::Z * 0.4 * f64::from(k) / 60.0)
            .collect();
        follow(&mut c, &up);
        c.release();
        settle(&mut c, 3.0);
        assert!(c.min_z() >= -1e-6);
        assert!(c.coverage() < 0.8, "coverage {}", c.coverage());
        assert!(c.mean_speed() < 0.02, "still moving at {}", c.mean_speed());
    }

    #[test]
    fn a_fast_drag_stays_bounded() {
        let mut c = towel();
        let [a, ..] = c.corners();
        let from = c.positions()[a];
        assert!(c.grasp(from, 0.02).is_some());
        // 1.5 m/s sideways, then a jerk upward and back.
        let path: Vec<DVec3> = (1..=20)
            .map(|k| from + DVec3::new(0.025, 0.0, 0.0) * f64::from(k))
            .chain((1..=10).map(|k| from + DVec3::new(0.5, 0.0, 0.03 * f64::from(k))))
            .chain((1..=10).map(|k| from + DVec3::new(0.5 - 0.04 * f64::from(k), 0.0, 0.3)))
            .collect();
        follow(&mut c, &path);
        c.release();
        settle(&mut c, 3.0);
        assert!(c.positions().iter().all(|p| p.is_finite()));
        assert!(c.min_z() >= -1e-6);
        assert!(c.max_stretch() < 1.1, "stretched to {}", c.max_stretch());
        assert!(c.mean_speed() < 0.02, "still moving at {}", c.mean_speed());
    }

    #[test]
    fn pinching_takes_the_upper_layer() {
        let mut c = towel();
        // Fold a corner onto the middle: two layers there.
        let [a, ..] = c.corners();
        let middle = c.index(12, 12);
        let (from, to) = (
            c.positions()[a],
            c.positions()[middle] + DVec3::Z * c.thickness_m,
        );
        pinch_and_place(&mut c, from, to, 0.12);
        let top = c.positions()[a];
        let p = c.pinchable(top, 0.02).expect("something to pinch");
        assert!(
            c.positions()[p].z > 0.8 * c.thickness_m,
            "pinched the lower layer at {}",
            c.positions()[p].z
        );
    }

    fn keep(p: DVec3) -> bool {
        (0.3..0.75).contains(&p.x) && p.y.abs() < 0.35
    }

    /// Plays `m` as the arm would: at 60 Hz, then a 1.5 s settle.
    fn execute(c: &mut Cloth, m: &ClothMove) {
        assert!(c.grasp_between(0, m.pick, m.closing()).is_some());
        follow(c, &m.arc(FPS));
        c.release();
        settle(c, 1.5);
    }

    #[test]
    fn pads_hold_the_patch_between_them() {
        let mut c = towel();
        let [a, ..] = c.corners();
        let tip = c.positions()[a];
        // jaws closing along x, fingers down: the corner and its
        // neighbour along x (1.25 cm off, within the 1.5 cm half-opening),
        // not its neighbour along y (beyond the 1 cm half pad width)
        assert!(c.grasp_patch_at(1, a, tip, DVec3::X, DVec3::NEG_Z));
        let held = c.held_by(1);
        assert_eq!(held[0], a);
        let (i, j) = (a % c.nx(), a / c.nx());
        let along_x = c.index(if i == 0 { 1 } else { i - 1 }, j);
        let along_y = c.index(i, if j == 0 { 1 } else { j - 1 });
        assert!(
            held.contains(&along_x) && !held.contains(&along_y),
            "{held:?}"
        );
        // turned a quarter, it takes the one along y instead
        assert!(c.grasp_patch_at(1, a, tip, DVec3::Y, DVec3::NEG_Z));
        let held = c.held_by(1);
        assert!(
            held.contains(&along_y) && !held.contains(&along_x),
            "{held:?}"
        );
        // lifted, the patch keeps its shape against the fingertips
        let d = c.positions()[along_y] - c.positions()[a];
        for k in 1..=30 {
            c.step_hands(
                1.0 / 60.0,
                &[DVec3::ZERO, tip + DVec3::Z * 0.01 * f64::from(k)],
            );
        }
        let d2 = c.positions()[along_y] - c.positions()[a];
        assert!(d.distance(d2) < 1e-9, "{d} -> {d2}");
        // a hand cannot take what the other holds
        assert!(!c.grasp_patch_at(0, along_y, tip, DVec3::X, DVec3::NEG_Z));
    }

    #[test]
    fn a_flat_cloth_needs_no_spreading() {
        assert!(towel().choose_spread(keep).is_none());
    }

    #[test]
    fn spreading_undoes_a_diagonal_fold_as_predicted() {
        let mut c = towel();
        let [a, _, far, _] = c.corners();
        let (from, to) = (
            c.positions()[a],
            c.positions()[far] + DVec3::Z * c.thickness_m,
        );
        pinch_and_place(&mut c, from, to, 0.12);
        let folded = c.coverage();
        let mut moves = 0;
        while let Some(choice) = c.choose_spread(keep) {
            let predicted = choice.tried[0].1;
            assert!(choice.tried.iter().all(|t| t.1 <= predicted));
            execute(&mut c, &choice.best);
            let got = c.coverage();
            assert!(
                (got - predicted).abs() < 0.05,
                "predicted {predicted}, got {got}"
            );
            moves += 1;
            assert!(moves <= 4, "still spreading after {moves} moves");
        }
        // the pads hold a patch of the corner, not a point: one move
        // leaves it about 89% flat
        assert!(c.coverage() > 0.85, "{folded} -> {}", c.coverage());
    }

    #[test]
    fn spreading_improves_a_crumple_then_stops() {
        let mut c = towel();
        let centre = c.positions()[c.index(12, 12)];
        assert!(c.grasp(centre, 0.02).is_some());
        let up: Vec<DVec3> = (1..=60)
            .map(|k| centre + DVec3::Z * 0.4 * f64::from(k) / 60.0)
            .collect();
        follow(&mut c, &up);
        c.release();
        settle(&mut c, 2.0);
        let crumpled = c.coverage();
        let mut moves = 0;
        while let Some(choice) = c.choose_spread(keep) {
            execute(&mut c, &choice.best);
            moves += 1;
            assert!(moves <= 6, "no end to spreading");
        }
        assert!(
            c.coverage() > crumpled + 0.05,
            "{crumpled} -> {}",
            c.coverage()
        );
    }

    #[test]
    fn two_hands_share_the_cloth_but_not_a_particle() {
        let mut c = towel();
        let [a, b, ..] = c.corners();
        let (pa, pb) = (c.positions()[a], c.positions()[b]);
        assert_eq!(c.grasp_with(0, pa, 0.01), Some(a));
        assert_eq!(c.grasp_with(1, pa, 0.01), None, "one particle, two hands");
        assert!(c.grasp_particle(1, b));
        assert!(!c.grasp_particle(1, a));
        assert_eq!((c.pinched_by(0), c.pinched_by(1)), (Some(a), Some(b)));
        // lifted by two corners the cloth hangs between the hands
        let up = DVec3::Z * 0.35;
        for k in 1..=60 {
            let s = f64::from(k) / 60.0;
            c.step_hands(1.0 / 60.0, &[pa + up * s, pb + up * s]);
        }
        for _ in 0..60 {
            c.step_hands(1.0 / 60.0, &[pa + up, pb + up]);
        }
        assert!(c.positions()[a].distance(pa + up) < 1e-6);
        assert!(c.positions()[b].distance(pb + up) < 1e-6);
        assert!(c.max_stretch() < 1.1, "stretched {}", c.max_stretch());
        assert!(c.min_z() > 0.03, "still on the table: {}", c.min_z());
        c.release_hand(0);
        assert_eq!((c.pinched_by(0), c.pinched_by(1)), (None, Some(b)));
    }

    #[test]
    fn two_hands_hang_and_lay_a_crumple_flat() {
        let mut c = towel();
        let centre = c.positions()[c.index(13, 11)];
        assert!(c.grasp(centre, 0.02).is_some());
        let up: Vec<DVec3> = (1..=60)
            .map(|k| centre + DVec3::Z * 0.4 * f64::from(k) / 60.0)
            .collect();
        follow(&mut c, &up);
        c.release();
        settle(&mut c, 2.0);
        let crumpled = c.coverage();
        assert!(crumpled < 0.6, "not crumpled: {crumpled}");
        let tips = [DVec3::new(0.4, -0.2, 0.3), DVec3::new(0.4, 0.2, 0.3)];
        // either arm may lift first: both lays help, the better spreads it
        let (script, after) = [-1.0, 1.0]
            .map(|side| c.hang_and_lay(keep, tips, side).expect("a place fits"))
            .into_iter()
            .inspect(|(_, a)| assert!(a.coverage() > crumpled + 0.1, "{}", a.coverage()))
            .max_by(|a, b| a.1.coverage().total_cmp(&b.1.coverage()))
            .unwrap();
        assert!(after.coverage() > 0.9, "{crumpled} -> {}", after.coverage());
        // the script replays to the same cloth
        let mut again = c.clone();
        script.play(&mut again);
        assert!((again.coverage() - after.coverage()).abs() < 1e-9);
        // each hand catches, and both let go
        let caught = |h| {
            script
                .events
                .iter()
                .any(|(_, e)| matches!(e, HandEvent::Grasp { hand, .. } if *hand == h))
        };
        assert!(caught(0) && caught(1));
        assert!(again.pinches.is_empty());
        assert!(script.tips.iter().flatten().all(|p| p.z > -1e-9));
    }

    #[test]
    fn a_stiff_sheet_springs_back_and_hangs_stiffer() {
        let felt = || {
            let mut c = towel();
            c.set_stiffness(Some(3e-3));
            c.bend_set_s = f64::INFINITY;
            c
        };
        // folded corner to corner, it opens again once let go
        let mut c = felt();
        let [a, _, far, _] = c.corners();
        let (from, to) = (
            c.positions()[a],
            c.positions()[far] + DVec3::Z * c.thickness_m,
        );
        pinch_and_place(&mut c, from, to, 0.12);
        assert!(c.coverage() > 0.95, "felt stayed folded: {}", c.coverage());
        assert!(c.max_stretch() < 1.05);
        // hung by the middle, it sags less than the towel
        let hang = |mut c: Cloth| {
            let mid = c.positions()[c.index(12, 12)];
            assert!(c.grasp(mid, 0.02).is_some());
            let up: Vec<DVec3> = (1..=60)
                .map(|k| mid + DVec3::Z * 0.4 * f64::from(k) / 60.0)
                .collect();
            follow(&mut c, &up);
            settle(&mut c, 1.0);
            c.min_z()
        };
        let (limp, stiff) = (hang(towel()), hang(felt()));
        assert!(
            stiff > limp + 0.02,
            "towel hangs to {limp}, felt to {stiff}"
        );
    }
}
