//! Game pieces: their shapes as signed distances (PLAN.md D4: analytic where they can be), how they
//! give under a squeeze, and how MuJoCo sees them for ordinary rigid contact.
use library::{PieceLaw, PieceShape, IN, LBF, PSI};
use model::math::*;
use model::V3;

/// MuJoCo collision bits: what touches what
pub const BIT_CARPET: u32 = 1;
pub const BIT_ROBOT: u32 = 2;
pub const BIT_PIECE: u32 = 4;
pub const BIT_WHEEL: u32 = 8;
pub const BIT_SOFT: u32 = 16;
pub const BIT_FIELD: u32 = 32;
/// a hollow piece's walls, which only the field sees (a branch goes up inside it)
pub const BIT_HOLLOW: u32 = 64;
/// Robot panels too wide to pass through any tube in this library.
pub const BIT_PANEL: u32 = 128;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    Sphere { r: f64 },
    /// along local z
    Tube { r: f64, r_in: f64, half: f64 },
    Cylinder { r: f64, half: f64 },
    Box { half: V3 },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Law {
    Rigid,
    /// gauge pressure (Pa) and a skin stiffness (N/m per m of width)
    Inflated { pressure: f64, skin: f64 },
    /// plate force k0*xc*(e^(s/xc)-1), s the total squeeze
    Foam { k0: f64, xc: f64 },
}

#[derive(Debug, Clone)]
pub struct PieceKind {
    pub id: String,
    pub name: String,
    pub shape: Shape,
    pub mass: f64,
    pub law: Law,
    /// friction surface id, for the library's tread-surface pairs
    pub surface: String,
    pub color: String,
    pub measured: bool,
}

impl PieceKind {
    pub fn from_library(p: &library::Piece) -> Self {
        let shape = match p.shape {
            PieceShape::Sphere { d_in } => Shape::Sphere { r: d_in * IN / 2.0 },
            PieceShape::Tube { outer_d_in, inner_d_in, length_in } => Shape::Tube { r: outer_d_in * IN / 2.0, r_in: inner_d_in * IN / 2.0, half: length_in * IN / 2.0 },
            PieceShape::Cylinder { d_in, length_in } => Shape::Cylinder { r: d_in * IN / 2.0, half: length_in * IN / 2.0 },
            PieceShape::Box { x_in, y_in, z_in } => Shape::Box { half: [x_in * IN / 2.0, y_in * IN / 2.0, z_in * IN / 2.0] },
        };
        let law = match &p.law {
            PieceLaw::Rigid => Law::Rigid,
            PieceLaw::Inflated { psi, choice, skin_n_per_m } => Law::Inflated { pressure: psi.get(*choice).or(psi.first()).copied().unwrap_or(1.0) * PSI, skin: *skin_n_per_m },
            PieceLaw::Foam { k0_lb_per_in, xc_in } => Law::Foam { k0: k0_lb_per_in * LBF / IN, xc: xc_in * IN },
        };
        PieceKind { id: p.id.clone(), name: p.name.clone(), shape, mass: p.mass_kg, law, surface: p.surface.clone(), color: p.color.clone(), measured: p.measured }
    }

    /// the radius of a sphere that holds it (for quick distance checks)
    pub fn bound(&self) -> f64 {
        match self.shape {
            Shape::Sphere { r } => r,
            Shape::Tube { r, half, .. } | Shape::Cylinder { r, half } => (r * r + half * half).sqrt(),
            Shape::Box { half } => len(half),
        }
    }

    /// How high its centre sits when lying on the floor, and the turn that lays it down.
    pub fn resting(&self) -> (f64, Quat) {
        match self.shape {
            Shape::Sphere { r } => (r, QI),
            // lying on its side, its axis along y
            Shape::Tube { r, .. } | Shape::Cylinder { r, .. } => (r, axis_angle([1.0, 0.0, 0.0], std::f64::consts::FRAC_PI_2)),
            Shape::Box { half } => (half[2], QI),
        }
    }

    /// Signed distance from a point in the piece's own frame to its outer surface (negative inside).
    pub fn sdf_local(&self, p: V3) -> f64 {
        match self.shape {
            Shape::Sphere { r } => len(p) - r,
            Shape::Tube { r, half, .. } | Shape::Cylinder { r, half } => {
                let radius = p[0].hypot(p[1]);
                let dr = match self.shape {
                    Shape::Tube { r_in, .. } => (radius - r).max(r_in - radius),
                    _ => radius - r,
                };
                let dz = p[2].abs() - half;
                let out = (dr.max(0.0).powi(2) + dz.max(0.0).powi(2)).sqrt();
                out + dr.max(dz).min(0.0)
            }
            Shape::Box { half } => {
                let q = [p[0].abs() - half[0], p[1].abs() - half[1], p[2].abs() - half[2]];
                len([q[0].max(0.0), q[1].max(0.0), q[2].max(0.0)]) + q[0].max(q[1]).max(q[2]).min(0.0)
            }
        }
    }

    /// The outward direction of the surface nearest a point (own frame).
    pub fn grad_local(&self, p: V3) -> V3 {
        match self.shape {
            Shape::Sphere { .. } => norm(p),
            _ => {
                let h = 1e-5;
                let g = [
                    self.sdf_local([p[0] + h, p[1], p[2]]) - self.sdf_local([p[0] - h, p[1], p[2]]),
                    self.sdf_local([p[0], p[1] + h, p[2]]) - self.sdf_local([p[0], p[1] - h, p[2]]),
                    self.sdf_local([p[0], p[1], p[2] + h]) - self.sdf_local([p[0], p[1], p[2] - h]),
                ];
                norm(g)
            }
        }
    }

    /// Distance by which a compliant wheel's undeflected rim passes its first contact.
    /// The rim can extend past a thin pipe wall while the compressed tread stays outside.
    pub fn wheel_penetration(&self, center: V3, rim: V3) -> f64 {
        let Shape::Tube { r, r_in, half } = self.shape else { return -self.sdf_local(rim) };
        if center[0].hypot(center[1]) >= r && center[2].abs() <= half {
            // Against the exterior, compression is normal to the wall. Wheel material
            // extending past the inside radius still loads the outer surface.
            return (r-rim[0].hypot(rim[1])).min(half-rim[2].abs());
        }
        self.tube_overlap(center, rim, r, r_in, half)
    }

    /// Portion of a segment left after its first intersection with the annular wall.
    pub fn tube_overlap(&self, center: V3, rim: V3, r: f64, r_in: f64, half: f64) -> f64 {
        let d = sub(rim, center);
        // Parameter along the radius, 0 at the wheel centre and 1 at the rim.
        let radial_interval = |radius: f64| -> Option<(f64, f64)> {
            let a = d[0]*d[0] + d[1]*d[1];
            let b = center[0]*d[0] + center[1]*d[1];
            let c = center[0]*center[0] + center[1]*center[1] - radius*radius;
            if a < 1e-16 { return (c <= 0.).then_some((f64::NEG_INFINITY, f64::INFINITY)); }
            let disc = b*b - a*c;
            (disc >= 0.).then(|| ((-b-disc.sqrt())/a, (-b+disc.sqrt())/a))
        };
        let Some((mut enter, mut leave)) = radial_interval(r) else { return 0. };
        if d[2].abs() > 1e-10 {
            let z0 = (-half-center[2])/d[2];
            let z1 = (half-center[2])/d[2];
            enter = enter.max(z0.min(z1));
            leave = leave.min(z0.max(z1));
        } else if center[2].abs() > half { return 0.; }
        enter = enter.max(0.);
        if let Some((inner_in, inner_out)) = radial_interval(r_in) {
            if enter >= inner_in && enter < inner_out { enter = inner_out; }
        }
        if enter < leave && enter < 1. { (1.-enter)*len(d) } else { 0. }
    }

    /// The surface's curvature (1/m) at a point near it (own frame), along a direction `t` that
    /// lies in the surface (own frame).
    pub fn curvature_local(&self, p: V3, t: V3) -> f64 {
        match self.shape {
            Shape::Sphere { r } => 1.0 / r,
            Shape::Tube { r, half, .. } | Shape::Cylinder { r, half } => {
                // on the round side: 1/r across the axis, 0 along it; the ends are flat
                let side = (p[0] * p[0] + p[1] * p[1]).sqrt() - r;
                let end = p[2].abs() - half;
                if end > side { 0.0 } else { (1.0 - t[2] * t[2]).max(0.0) / r }
            }
            Shape::Box { .. } => 0.0,
        }
    }

    /// Force a slice of a hard surface (width `w`, relative radius of curvature `r_eff`) takes to
    /// push `d` into the piece, and the piece's own share of the stiffness. Rigid pieces give
    /// nothing (infinite).
    /// `along` is where the slice's middle is along the roller's axis, from the piece's centre:
    /// a ball's squeeze falls off as y^2/2r across the slice, so it matters for wide slices.
    /// For a ball `d` is the depth at the slice's middle, below zero when only the slice's edge
    /// reaches the ball's patch.
    pub fn force(&self, d: f64, w: f64, r_eff: f64, r_roller: f64, along: f64) -> f64 {
        if d <= 0.0 && !matches!(self.law, Law::Foam { .. }) { return 0.0; }
        match self.law {
            Law::Rigid => f64::INFINITY,
            Law::Inflated { pressure, skin } => {
                // the flattened patch is about 2*sqrt(2 r d) long round the ball, `w` wide
                pressure * w * 2.0 * (2.0 * r_eff * d).sqrt() + skin * w * d
            }
            Law::Foam { k0, xc } => {
                // A plate pressing d into the ball squeezes it as two plates would by 2d (the
                // measured law, `plate_force`). A slice of a roller is a strip of that plate: the
                // strips across the round patch, each pressing by its own depth, have to add up
                // to the plate's force. That holds when a strip carries f(u) per metre of width
                // at depth u (below), the solution of the sum as an Abel equation. A slice of
                // width w at depth d carries f over the part of the patch it covers (the depth
                // falls off as y^2/2r across it). A curved roller presses less than a plate
                // (rebuilt-sim-native mechanism.rs `curvature`).
                let r = match self.shape { Shape::Sphere { r } => r, _ => r_eff };
                let curv = if r_roller.is_finite() { (r_roller / (r + r_roller)).sqrt() } else { 1.0 };
                foam_strip(k0, xc, r, d, w, along) * curv
            }
        }
    }

    /// Force a flat rigid surface takes to press `d` into the piece (a plate, a bar, a robot's
    /// hull): an inflated ball's pressure over the flattened patch plus its skin, or a foam's
    /// plate curve. `None` for a rigid piece.
    pub fn plate_force(&self, d: f64) -> Option<f64> {
        let d = d.max(0.0);
        let r = match self.shape { Shape::Sphere { r } => r, Shape::Tube { r, .. } | Shape::Cylinder { r, .. } => r, Shape::Box { half } => half[0].min(half[1]).min(half[2]) };
        match self.law {
            Law::Rigid => None,
            Law::Inflated { pressure, skin } => {
                let patch = std::f64::consts::PI * (2.0 * r * d - d * d).max(0.0);
                Some(pressure * patch + skin * 2.0 * (2.0 * r * d).sqrt() * d)
            }
            // a plate pressing d into the ball squeezes it as two plates would by 2d (see `force`)
            Law::Foam { k0, xc } => Some(k0 * xc * (((2.0 * d) / xc).min(6.0).exp() - 1.0)),
        }
    }

    pub fn soft(&self) -> bool { !matches!(self.law, Law::Rigid) }

    /// The MJCF for a free piece named `name` at a pose, colliding as `contype`/`conaffinity`.
    pub fn mjcf(&self, name: &str, pos: V3, quat: Quat, friction: f64) -> String {
        let fr = format!("friction=\"{friction} 0.005 0.0001\"");
        // a soft piece meets the robot through our own contact (`contact::soft_rigid`), in real
        // units; MuJoCo's soft contact only for the carpet, the field and other pieces
        let col = if self.soft() { format!("contype=\"{BIT_SOFT}\" conaffinity=\"{}\"", BIT_CARPET | BIT_PIECE | BIT_FIELD | BIT_SOFT) }
            else { format!("contype=\"{BIT_PIECE}\" conaffinity=\"{}\"", BIT_CARPET | BIT_ROBOT | BIT_PIECE | BIT_FIELD | BIT_SOFT) };
        // Smooth rolling against the floor and broad panels. Branches, slender robot
        // components and other game pieces contact the hollow wall.
        let solid = format!("contype=\"0\" conaffinity=\"{}\"", BIT_CARPET | BIT_PANEL);
        let walls = format!("contype=\"{BIT_HOLLOW}\" conaffinity=\"{}\"", BIT_FIELD | BIT_ROBOT | BIT_PIECE | BIT_SOFT | BIT_HOLLOW);
        let soft = match self.law { Law::Rigid => "", _ => " solref=\"0.02 0.5\"" };
        let geoms = match self.shape {
            Shape::Sphere { r } => format!("<geom type=\"sphere\" size=\"{r}\" mass=\"{}\" {fr} {col}{soft}/>", self.mass),
            // a hollow tube is a ring of thin walls, so a REEF branch can go up inside it
            Shape::Tube { r, r_in, half } => {
                let n = 16;
                let (mid, t) = ((r + r_in) / 2.0, (r - r_in).max(0.002));
                let w = mid * (std::f64::consts::PI / n as f64).tan() * 1.05;
                let ring: String = (0..n).map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / n as f64;
                    let q = axis_angle([0.0, 0.0, 1.0], a);
                    format!("<geom type=\"box\" size=\"{} {w} {half}\" pos=\"{} {} 0\" quat=\"{} {} {} {}\" mass=\"0\" {fr} {walls}{soft}/>",
                        t / 2.0, mid * a.cos(), mid * a.sin(), q[0], q[1], q[2], q[3])
                }).collect();
                format!("<geom type=\"cylinder\" size=\"{r} {half}\" mass=\"0\" {fr} {solid}{soft}/>{ring}")
            }
            Shape::Cylinder { r, half } => format!("<geom type=\"cylinder\" size=\"{r} {half}\" mass=\"{}\" {fr} {col}{soft}/>", self.mass),
            Shape::Box { half } => format!("<geom type=\"box\" size=\"{} {} {}\" mass=\"{}\" {fr} {col}{soft}/>", half[0], half[1], half[2], self.mass),
        };
        // a hollow tube's mass sits in its wall: its inertia is a thin-walled tube's, not a rod's
        let inertial = match self.shape {
            Shape::Tube { r, r_in, half } => {
                let m = self.mass;
                let ixx = m / 12.0 * (3.0 * (r * r + r_in * r_in) + (2.0 * half).powi(2));
                let izz = m / 2.0 * (r * r + r_in * r_in);
                format!("<inertial pos=\"0 0 0\" mass=\"{m}\" diaginertia=\"{ixx} {ixx} {izz}\"/>")
            }
            Shape::Sphere { r } if !matches!(self.law, Law::Rigid) => {
                // a playground ball is a shell; a foam ball (FUEL) is solid all through
                let i = if matches!(self.law, Law::Inflated { .. }) { 2.0 / 3.0 } else { 0.4 } * self.mass * r * r;
                format!("<inertial pos=\"0 0 0\" mass=\"{}\" diaginertia=\"{i} {i} {i}\"/>", self.mass)
            }
            _ => String::new(),
        };
        let geoms = if inertial.is_empty() { geoms } else { geoms.replace(&format!(" mass=\"{}\"", self.mass), "") };
        format!("<body name=\"{name}\" pos=\"{} {} {}\" quat=\"{} {} {} {}\"><freejoint name=\"{name}\"/>{inertial}{geoms}</body>",
            pos[0], pos[1], pos[2], quat[0], quat[1], quat[2], quat[3])
    }
}

/// The force a strip of a flat plate, `w` wide, takes to press `d` (at the strip's middle) into
/// a foam ball of radius `r` whose plate law is k0*xc*(e^(2d/xc)-1); the strip's middle is
/// `along` from the ball's centre. Per metre of width at depth u a strip carries
/// f(u) = k0*xc*sqrt(b)*e^(bu)*erf(sqrt(bu))/sqrt(2*pi*r), b = 2/xc, so that the strips across a
/// whole patch (u = D - y^2/2r) add up to the plate law exactly, however wide they are. With
/// y = sqrt(2rD)*sin(t) the integral over the strip is smooth: 8 Gauss points are plenty.
fn foam_strip(k0: f64, xc: f64, r: f64, d: f64, w: f64, along: f64) -> f64 {
    // the deepest point, straight across from the ball's centre, and the patch's half-width
    let deepest = d + along * along / (2.0 * r);
    if deepest <= 0.0 || w <= 0.0 { return 0.0; }
    let b = 2.0 / xc;
    let f = |u: f64| { let bu = (b * u.max(0.0)).min(6.0); k0 * xc * b.sqrt() * bu.exp() * erf(bu.sqrt()) / (2.0 * std::f64::consts::PI * r).sqrt() };
    let a = (2.0 * r * deepest).sqrt();
    let t0 = ((along - 0.5 * w) / a).clamp(-1.0, 1.0).asin();
    let t1 = ((along + 0.5 * w) / a).clamp(-1.0, 1.0).asin();
    if t1 <= t0 { return 0.0; }
    const X: [f64; 4] = [0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 4] = [0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    // the integrand peaks at the deepest point: a panel either side of it
    let panels: &[(f64, f64)] = if t0 < 0.0 && t1 > 0.0 { &[(t0, 0.0), (0.0, t1)] } else { &[(t0, t1)] };
    let mut sum = 0.0;
    for &(lo, hi) in panels {
        let (mid, half) = (0.5 * (lo + hi), 0.5 * (hi - lo));
        for (x, wt) in X.iter().zip(W) {
            for t in [mid - half * x, mid + half * x] {
                let c = t.cos();
                sum += wt * f(deepest * c * c) * c * half;
            }
        }
    }
    a * sum
}

/// The error function by its series: exact to rounding for the arguments here (at most sqrt 6).
fn erf(x: f64) -> f64 {
    let x2 = x * x;
    let (mut term, mut sum) = (x, x);
    for n in 1..80 {
        term *= -x2 / n as f64;
        let add = term / (2 * n + 1) as f64;
        sum += add;
        if add.abs() <= 1e-17 * sum.abs() { break; }
    }
    sum * 2.0 / std::f64::consts::PI.sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn erf_matches_known_values() {
        for (x, want) in [(0.0, 0.0), (0.1, 0.1124629160182849), (0.5, 0.5204998778130465), (1.0, 0.8427007929497149), (2.0, 0.9953222650189527), (2.449, 0.9994666230534156)] {
            assert!((erf(x) - want).abs() < 1e-12, "erf({x}) = {} not {want}", erf(x));
        }
    }

    /// A wide flat roller pressing a FUEL: its slices, each at its own depth, add up to the
    /// measured plate law (the old per-slice share gave 0.62-0.80 of it, so FUEL felt about a
    /// third too soft against rollers but right against plates).
    #[test]
    fn foam_slices_add_up_to_the_plate_law() {
        let lib = library::Library::builtin();
        let f = PieceKind::from_library(lib.piece("fuel-2026").unwrap());
        let Shape::Sphere { r } = f.shape else { panic!() };
        for depth_in in [0.0625, 0.125, 0.25, 0.5, 0.75] {
            let d = depth_in * IN;
            let plate = f.plate_force(d).unwrap();
            // a roller's slices are at most 12.5 mm wide (`RollerSurface::slices_for`)
            for w in [0.004, 0.0125, 0.03] {
                // the ball's centre anywhere against the slices
                for shift in [0.0, 0.3, 0.5] {
                    let n = (0.4 / w) as i32;
                    let total: f64 = (-n..=n).map(|i| {
                        // as contact.rs does: a slice counts when its point nearest the ball's
                        // centre is in the patch, and gives the depth at its middle
                        let y = (i as f64 + shift) * w;
                        let near = y - y.clamp(-0.5 * w, 0.5 * w);
                        if d - near * near / (2.0 * r) <= 0.0 { 0.0 } else { f.force(d - y * y / (2.0 * r), w, r, f64::INFINITY, y) }
                    }).sum();
                    assert!((total / plate - 1.0).abs() < 1e-3, "{depth_in} in, {w} m slices, shift {shift}: {total} N vs plate {plate} N");
                }
            }
            // one slice wider than the patch takes the whole plate law
            assert!((f.force(d, 1.0, r, f64::INFINITY, 0.0) / plate - 1.0).abs() < 1e-6);
        }
    }
    #[test]
    fn coral_sdf_and_curvature() {
        let lib = library::Library::builtin();
        let c = PieceKind::from_library(lib.piece("coral-2025").unwrap());
        let Shape::Tube { r, r_in, half } = c.shape else { panic!() };
        assert!((c.sdf_local([r + 0.01, 0.0, 0.0]) - 0.01).abs() < 1e-9);
        assert!((c.sdf_local([(r + r_in) * 0.5, 0.0, half + 0.02]) - 0.02).abs() < 1e-9);
        assert!((c.sdf_local([0.0, 0.0, 0.0]) - r_in).abs() < 1e-9);
        assert!(c.sdf_local([(r + r_in) * 0.5, 0.0, 0.0]) < 0.0);
        assert!((c.wheel_penetration([r+0.02,0.,0.], [r-0.01,0.,0.])-0.01).abs() < 1e-9);
        assert_eq!(c.wheel_penetration([0.,0.,half+0.01], [0.,0.,half-0.01]), 0.);
        let g = c.grad_local([r + 0.01, 0.0, 0.0]);
        assert!((g[0] - 1.0).abs() < 1e-6);
        // curvature: 1/r round the pipe, 0 along it
        assert!((c.curvature_local([r, 0.0, 0.0], [0.0, 1.0, 0.0]) - 1.0 / r).abs() < 1e-9);
        assert!(c.curvature_local([r, 0.0, 0.0], [0.0, 0.0, 1.0]).abs() < 1e-9);
    }

    #[test]
    fn fuel_plate_squeeze_follows_the_measured_curve() {
        // FUEL between two plates, 1 in. of total squeeze: k0*xc*(e^1 - 1), about 34 lbf
        let lib = library::Library::builtin();
        let f = PieceKind::from_library(lib.piece("fuel-2026").unwrap());
        let Shape::Sphere { r } = f.shape else { panic!() };
        let d = 0.5 * IN;
        let patch = 2.0 * (2.0 * r * d).sqrt();
        let force = f.force(d, patch, r, f64::INFINITY, 0.0);
        let want = 19.8 * LBF / IN * IN * (1f64.exp() - 1.0);
        assert!((force / want - 1.0).abs() < 1e-6, "{force} vs {want}");
    }

    #[test]
    fn algae_is_held_up_by_pressure() {
        let lib = library::Library::builtin();
        let a = PieceKind::from_library(lib.piece("algae-2025").unwrap());
        // more squeeze, more patch, more force; about the ball's own weight at a few mm on a 1 in. strip
        let f1 = a.force(0.002, 0.0254, 0.2, f64::INFINITY, 0.0);
        let f2 = a.force(0.008, 0.0254, 0.2, f64::INFINITY, 0.0);
        assert!(f2 > f1 && f1 > 0.0);
    }
}
