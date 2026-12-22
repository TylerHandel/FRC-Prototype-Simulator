//! A running simulation: a project's robot compiled into a MuJoCo model (D3), on the Bench or the
//! field, stepped with its motors, battery, controllers, roller contact and concept pickups.
//!
//! Frames: the robot's links are bodies whose frames line up with the robot frame at the design
//! pose, each placed at its joint's anchor (the chassis at the robot's origin). So a roller or a
//! shape's place in its link's body frame is just its design position minus the body's origin.
use crate::contact::{self, Bristles, RollerState, RollerSurface, SliceContact};
use crate::control;
use crate::electrical::Bus;
use crate::engine::{Engine, Obj};
use crate::game::{Card, Doing, Event, GamePack, Match, StaticShape, plain};
use crate::motor::Motor;
use crate::piece::PieceKind;
use crate::swerve;
use library::Library;
use model::math::*;
use model::*;
use std::collections::HashMap;
use std::fmt::Write as _;

const G: f64 = 9.81;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// the robot held still, pieces sent at it (M1)
    Bench,
    /// the robot free on the game's field
    Field,
    /// the robot free on bare carpet (Build)
    Carpet,
    /// archetype practice on carpet with a replaceable game piece
    TestDrive,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum TubeOrientation { #[default] Crosswise, EndOn, Upright }

/// What to build besides the robot.
#[derive(Debug, Clone)]
pub struct Scene {
    pub mode: Mode,
    /// x, y, yaw (field or carpet)
    pub start: [f64; 3],
    /// put this wheel on every roller (Bench comparisons, D19)
    pub wheel_override: Option<String>,
    /// pieces besides the game's
    pub pieces: Vec<Spawn>,
    /// the game's own pieces and feeders (Field)
    pub game_pieces: bool,
    /// the field (Field): from the app or a folder of the user's
    pub game: Option<GamePack>,
    /// how fast the carpet runs under a robot held still, m/s (Bench): the same as the robot
    /// driving over it
    pub carpet_speed: f64,
}

impl Scene {
    pub fn bench() -> Self { Scene { mode: Mode::Bench, start: [0.0; 3], wheel_override: None, pieces: vec![], game_pieces: false, game: None, carpet_speed: 0.0 } }
    pub fn carpet() -> Self { Scene { mode: Mode::Carpet, start: [0.0; 3], wheel_override: None, pieces: vec![], game_pieces: false, game: None, carpet_speed: 0.0 } }
    pub fn field(game: &GamePack) -> Self {
        Scene { mode: Mode::Field, start: [game.start.pos[0], game.start.pos[1], game.start.yaw_deg.to_radians()], wheel_override: None, pieces: vec![], game_pieces: true, game: Some(game.clone()), carpet_speed: 0.0 }
    }
}

/// A piece to put in the world: where, which way, how fast.
#[derive(Debug, Clone)]
pub struct Spawn { pub piece: String, pub pos: V3, pub quat: Quat, pub lin: V3, pub ang: V3 }

/// What the driver and the operator are asking for.
pub use crate::piece::{BIT_CARPET, BIT_FIELD, BIT_HOLLOW, BIT_PIECE, BIT_ROBOT, BIT_SOFT, BIT_WHEEL};

/// a piece this close to a seat, nearly still for this long, is scored where it lies
const SETTLE_REACH: f64 = 0.12;
const SETTLE_TIME: f64 = 0.3;

#[derive(Debug, Clone, Default)]
pub struct Commands {
    /// x, y (m/s) and turn (rad/s); field-relative when `field_relative`
    pub drive: [f64; 3],
    pub field_relative: bool,
    /// drive id -> volts (rollers) or speed (velocity control), while held
    pub run: HashMap<Id, f64>,
    /// drive id -> position target (joints)
    pub targets: HashMap<Id, f64>,
    /// let go of what these mechanisms hold, this step
    pub release: Vec<Id>,
    /// drive id -> the sensor (by name) that stops its run
    pub until: HashMap<Id, String>,
}

#[derive(Debug, Clone)]
struct LinkRt { id: Id, body: usize, origin: V3 }

#[derive(Debug, Clone)]
struct JointRt { id: Id, jnt: usize, kind: JointKind, range: Option<[f64; 2]>, followers: Vec<(usize, f64)>, spring: Option<Spring> }

/// A climber's hook. Once it has hold of something its tip stays there: its motor then lifts the
/// robot's whole weight, or stalls.
#[derive(Debug, Clone)]
struct ClimberRt {
    link: usize,
    /// its tip, in its link's frame
    tip: V3,
    /// where its tip took hold, and the robot's heading then
    holding: Option<(V3, f64)>,
}

#[derive(Debug, Clone)]
enum Target { Joint { joint: usize, act: usize }, Shaft { shaft: usize } }

#[derive(Debug, Clone)]
struct DriveRt {
    id: Id, name: String, motor: Motor, target: Target, control: Control, state: control::State, out: crate::motor::MotorOut, inertia: f64, brake: bool,
    /// a button was running it last step
    was_run: bool,
}

#[derive(Debug, Clone)]
struct ShaftRt {
    id: Id, omega: f64, angle: f64, inertia: f64, drag: f64,
    /// this step's torque from the pieces, and the tread's stiffness against turning (both at the shaft)
    torque: f64, stiffness: f64,
    /// the link the shaft's bearings and motor are on, and a roller's axis and ratio there
    mount: Option<(usize, V3, f64)>,
    /// speed before this step, and whether a motor moved it this step
    omega_before: f64, driven_step: bool,
}

/// A flywheel this close to the speed it was asked for shoots. (A shot 6 % slow falls a foot short.)
pub const UP_TO_SPEED: f64 = 0.97;

/// A shaft's next speed: the motor's torque and its back-EMF slope `kd`, the pieces' torque and
/// the tread's stiffness, and drag, all implicit where they depend on the speed (a light idler
/// gripped by many slices is stiff, and would ring if stepped explicitly).
fn shaft_speed(s: &ShaftRt, motor: f64, kd: f64, dt: f64) -> f64 {
    let j = s.inertia.max(1e-7);
    let k = s.stiffness * dt * dt;
    ((j + k) * s.omega + dt * (motor + kd * s.omega + s.torque)) / (j + k + dt * (kd + s.drag))
}

#[derive(Debug, Clone)]
struct RollerRt { id: Id, shaft: usize, ratio: f64, link: usize, center: V3, axis: V3, surface: RollerSurface, friction: Vec<(f64, f64)>, full: bool, wheel: String, radius: f64 }

#[derive(Debug, Clone)]
struct HolderRt {
    link: usize, pose: Pose, release: Release, piece: Option<usize>,
    /// a piece still on its way here: where from (in the chassis's frame), how long ago, how long it takes
    from: Option<(Pose, f64, f64)>,
}

impl HolderRt {
    /// the piece that has got here
    fn settled(&self) -> Option<usize> { self.piece.filter(|_| self.from.is_none()) }
}

/// Where a mechanism's pieces go next, and when.
#[derive(Debug, Clone)]
struct PassRt { to: usize, every: f64, drive: Option<Id> }

#[derive(Debug, Clone)]
struct MechRt { id: Id, full: bool, pickup: Option<(usize, Pose, V3, Option<Id>, Vec<String>, f64)>, holders: Vec<HolderRt>, dwell: HashMap<usize, f64>,
    pass: Option<PassRt>,
    /// until it can hand on the next one, s
    wait: f64,
    /// a store that moves its pieces up as the first ones leave
    flows: bool,
}

#[derive(Debug, Clone)]
enum SensorKind { Beam { link: usize, from: V3, to: V3 }, Limit { jnt: usize, at: f64, band: f64 } }

#[derive(Debug, Clone)]
struct SensorRt { name: String, kind: SensorKind, on: bool }

/// A sensor's reading, and where a beam break's beam is (for drawing).
#[derive(Debug, Clone, serde::Serialize)]
pub struct SensorSnap { pub name: String, pub on: bool, pub beam: Option<[V3; 2]> }

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PieceWhere { Free, Held { mech: Id }, Scored, Parked }

#[derive(Debug, Clone)]
struct PieceRt { kind: usize, jnt: usize, body: usize, at: PieceWhere, counted_on_field: bool, shown: Pose, park: V3, soft_geom: Option<usize>, collides: bool,
    /// pickups leave it alone until then: it was just let go or shot
    loose_until: f64,
    /// just shot: clear of the robot until then
    leaving: Option<f64> }

/// Concept: how fast a piece travels from one mechanism to the next, m/s, and how long one takes to
/// settle into its place.
const HAND_SPEED: f64 = 2.0;
const SETTLE_IN: f64 = 0.08;
/// and how fast a running pickup draws a piece in while it takes hold, m/s
const DRAW_SPEED: f64 = 1.0;

#[derive(Debug, Clone)]
struct FeederRt { last: f64, left: u32, piece: Option<usize> }

/// Where piece `i` is stored while it is off the field (parked, held or gone): far off the field,
/// 3 m from the next, stored by the engine so it touches nothing and sleeps.
fn park_spot(i: usize, k: &PieceKind) -> V3 { [200.0 + 3.0 * i as f64, 200.0, k.resting().0 + 0.001] }

/// A link's pose for drawing.
#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct LinkSnap { pub id: Id, pub pose: Pose }

#[derive(Debug, Clone, serde::Serialize)]
pub struct PieceSnap { pub index: usize, pub kind: String, pub pose: Pose, pub held: bool, pub scored: bool }

#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct DriveSnap { pub id: Id, pub volts: f64, pub current: f64, pub supply: f64, pub position: f64, pub speed: f64, pub target: f64, pub limited: bool }

#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct ContactSnap { pub piece: usize, pub tread_share: f64, pub point: V3, pub normal: V3, pub force: f64, pub sliding: bool, pub roller: Id }

#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct RollerSnap { pub zero: V3, pub id: Id, pub center: V3, pub axis: V3, pub angle: f64, pub speed: f64 }

#[derive(Debug, Clone, Copy)]
struct ReefTarget { right: bool, branch: V3, heading: f64 }

impl ReefTarget {
    fn error(self, robot: &Robot, position: Option<Id>, pos: V3, yaw: f64) -> V3 {
        let front = robot.frame.length * 0.5 + robot.frame.bumper_thickness + robot.controls.reef_gap(position);
        let turn = self.heading - yaw;
        [self.branch[0] - front*self.heading.cos() - pos[0], self.branch[1] - front*self.heading.sin() - pos[1],
         turn.sin().atan2(turn.cos())]
    }
}

#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct AlignmentSnap { pub right: bool, pub distance: f64, pub heading_error: f64 }

/// Everything a view needs to draw and plot one moment (D15).
#[derive(Debug, Clone, serde::Serialize)]
pub struct Snapshot {
    pub time: f64,
    pub links: Vec<LinkSnap>,
    pub pieces: Vec<PieceSnap>,
    pub rollers: Vec<RollerSnap>,
    pub drives: Vec<DriveSnap>,
    pub contacts: Vec<ContactSnap>,
    pub bus_voltage: f64,
    pub bus_current: f64,
    pub energy: f64,
    pub brownout: bool,
    pub breaker_heat: f64,
    pub com: V3,
    pub support: Vec<[f64; 2]>,
    /// how far the centre of mass is inside the wheels' footprint, m (negative: tipping)
    pub tip_margin: f64,
    pub speed: f64,
    pub score: f64,
    pub match_time: f64,
    pub phase: String,
    pub phase_left: f64,
    /// this alliance's goals that only count some of the time, and whether they do now
    pub goals: Vec<(String, bool)>,
    /// the game's tasks the robot is doing now (parked, off the ground)
    pub tasks: Vec<String>,
    pub sensors: Vec<SensorSnap>,
    pub active_position: Option<Id>,
    pub reef_alignment: Option<AlignmentSnap>,
}

pub struct World {
    pub engine: Engine,
    pub lib: Library,
    pub project: Project,
    pub scene: Scene,
    pub game: Option<std::sync::Arc<GamePack>>,
    active_position: Option<Id>,
    reef_target: Option<ReefTarget>,
    reef_velocity: V3,
    pub dt: f64,
    pub time: f64,
    pub cmd: Commands,
    pub bus: Bus,
    pub warnings: Vec<String>,
    pub matched: Match,
    /// the model as MuJoCo got it (for debugging)
    pub mjcf: String,
    links: Vec<LinkRt>,
    joints: Vec<JointRt>,
    drives: Vec<DriveRt>,
    shafts: Vec<ShaftRt>,
    rollers: Vec<RollerRt>,
    mechs: Vec<MechRt>,
    kinds: Vec<PieceKind>,
    pieces: Vec<PieceRt>,
    feeders: Vec<FeederRt>,
    drive: Option<swerve::Drive>,
    field_wheels: Vec<usize>,
    root_body: usize,
    root_joint: Option<usize>,
    bristles: Bristles,
    contacts: Vec<SliceContact>,
    contact_bodies: Vec<(Id, usize)>,
    roller_load: Vec<f64>,
    robot_bodies: Vec<usize>,
    /// (geom, link) for the robot's solid shapes
    robot_geoms: Vec<(usize, usize)>,
    sensors: Vec<SensorRt>,
    climbers: Vec<ClimberRt>,
    /// the Bench's moving carpet
    belt: Option<usize>,
    /// the match, summed up once its last points are judged
    pub card: Option<Card>,
    /// how long each free piece has sat still by a seat
    settle: HashMap<usize, (usize, f64)>,
}

fn f(v: f64) -> String { let s = format!("{v:.6}"); let s = s.trim_end_matches('0').trim_end_matches('.').to_string(); if s == "-0" || s.is_empty() { "0".into() } else { s } }
fn v3(v: V3) -> String { format!("{} {} {}", f(v[0]), f(v[1]), f(v[2])) }
fn q4(q: Quat) -> String { format!("{} {} {} {}", f(q[0]), f(q[1]), f(q[2]), f(q[3])) }
fn rgba(hex: &str, a: f64) -> String {
    let h = hex.trim_start_matches('#');
    let c = |i: usize| u8::from_str_radix(h.get(i..i + 2).unwrap_or("80"), 16).unwrap_or(128) as f64 / 255.0;
    format!("{} {} {} {}", f(c(0)), f(c(2)), f(c(4)), f(a))
}

/// mass properties of a link from its blocks (uniform density), scaled to `mass`: (com, inertia 3x3 about com)
fn link_inertia(shapes: &[Shape], mass: f64, fallback_com: V3) -> (V3, [f64; 9]) {
    let solid: Vec<&Shape> = shapes.iter().filter(|s| s.role != ShapeRole::Ghost).collect();
    let vol: f64 = solid.iter().map(|s| s.kind.volume()).sum();
    if solid.is_empty() || vol <= 0.0 {
        let i = 0.01 * mass;
        return (fallback_com, [i, 0.0, 0.0, 0.0, i, 0.0, 0.0, 0.0, i]);
    }
    let mut com = [0.0; 3];
    for s in &solid { com = add(com, scale(s.pose.pos, s.kind.volume() / vol)); }
    let mut it = [0.0; 9];
    for s in &solid {
        let m = mass * s.kind.volume() / vol;
        let d = match &s.kind {
            ShapeKind::Cylinder { radius, length } => { let a = m / 12.0 * (3.0 * radius * radius + length * length); [a, a, m / 2.0 * radius * radius] }
            ShapeKind::Sphere { radius } => { let a = 0.4 * m * radius * radius; [a, a, a] }
            // a box, or a hull taken as the box round it
            k => { let size = k.extents(); [m / 12.0 * (size[1].powi(2) + size[2].powi(2)), m / 12.0 * (size[0].powi(2) + size[2].powi(2)), m / 12.0 * (size[0].powi(2) + size[1].powi(2))] }
        };
        let r = qmat(s.pose.quat);
        // R diag(d) R^T, then the parallel-axis term
        for i in 0..3 { for j in 0..3 {
            let mut v = 0.0;
            for k in 0..3 { v += r[i * 3 + k] * d[k] * r[j * 3 + k]; }
            it[i * 3 + j] += v;
        } }
        let o = sub(s.pose.pos, com);
        let o2 = dot(o, o);
        for i in 0..3 { for j in 0..3 { it[i * 3 + j] += m * ((if i == j { o2 } else { 0.0 }) - o[i] * o[j]); } }
    }
    (com, it)
}

impl World {
    pub fn new(project: &Project, lib: &Library, scene: Scene) -> anyhow::Result<World> {
        let game = match scene.mode {
            Mode::Field => scene.game.clone().or_else(|| GamePack::builtin(&project.game)),
            Mode::TestDrive => scene.game.clone(),
            _ => None,
        };
        let r = &project.robot;
        let issues = model::validate::issues(r, lib);
        if let Some(e) = issues.iter().find(|i| i.severity == model::validate::Severity::Error) {
            anyhow::bail!("{}", e.message);
        }
        let full_any = r.mechanisms.iter().any(|m| project.fidelity(m) == Fidelity::Full);
        let dt = match (scene.mode, full_any) {
            (Mode::Bench, _) => 0.0005,
            (_, true) => 0.001,
            (_, false) => 0.002,
        };
        let mut warnings = Vec::new();

        // ---- the MJCF ----
        let mut x = String::new();
        let sleep = if scene.mode == Mode::Field { "<flag sleep=\"enable\"/>" } else { "" };
        let _ = write!(x, "<mujoco model=\"robot\"><compiler angle=\"radian\" inertiafromgeom=\"auto\"/>\
            <option timestep=\"{dt}\" integrator=\"implicitfast\" cone=\"elliptic\" impratio=\"10\" gravity=\"0 0 -{G}\">{sleep}</option>\
            <size memory=\"256M\"/><visual><global offwidth=\"64\" offheight=\"64\"/></visual>");
        // CAD hulls are meshes: MuJoCo takes the convex hull of each point set
        let mut assets = String::new();
        for l in &r.links {
            for (si, s) in l.shapes.iter().enumerate() {
                let ShapeKind::Hull { points } = &s.kind else { continue };
                let v: Vec<String> = points.iter().map(|p| v3(*p)).collect();
                let _ = write!(assets, "<mesh name=\"h{}_{si}\" vertex=\"{}\"/>", l.id, v.join(" "));
            }
        }
        if !assets.is_empty() { let _ = write!(x, "<asset>{assets}</asset>"); }
        x.push_str("<worldbody>");
        let environment = scene.game.as_ref().or(game.as_ref());
        let carpet_mu = environment.map_or(1.0, |g| g.field.carpet_friction);
        if scene.carpet_speed != 0.0 {
            // a belt, heavy enough that nothing slows it (its speed is set every step)
            let _ = write!(x, "<body name=\"belt\"><joint name=\"belt\" type=\"slide\" axis=\"1 0 0\"/><geom name=\"carpet\" type=\"box\" size=\"20 5 0.5\" pos=\"0 0 -0.5\" mass=\"500\" friction=\"{carpet_mu} 0.005 0.0001\" contype=\"{BIT_CARPET}\" conaffinity=\"0\"/></body>");
        } else {
            let _ = write!(x, "<geom name=\"carpet\" type=\"plane\" size=\"40 40 0.1\" friction=\"{carpet_mu} 0.005 0.0001\" contype=\"{BIT_CARPET}\" conaffinity=\"0\" rgba=\"0.2 0.2 0.22 1\"/>");
        }
        if let Some(g) = environment {
            for (i, s) in g.statics.iter().enumerate() {
                if s.ghost { continue; }
                let q = euler_to_quat(s.euler_deg.map(f64::to_radians));
                let (t, size) = match &s.shape {
                    StaticShape::Box { size } => ("box", v3(scale(*size, 0.5))),
                    StaticShape::Cylinder { radius, length } => ("cylinder", format!("{} {}", f(*radius), f(length / 2.0))),
                };
                let _ = write!(x, "<geom name=\"s{i}\" type=\"{t}\" size=\"{size}\" pos=\"{}\" quat=\"{}\" friction=\"0.5 0.005 0.0001\" contype=\"{}\" conaffinity=\"0\" rgba=\"{}\"/>", v3(s.pos), q4(q), BIT_FIELD, rgba(&s.color, 1.0));
            }
        }

        // the robot: bodies nested along the joint tree
        let order = r.link_order();
        let origin_of = |id: Id| -> V3 { if id == CHASSIS { [0.0; 3] } else { r.joint_of(id).map_or([0.0; 3], |j| j.anchor) } };
        let mut children: HashMap<Id, Vec<Id>> = HashMap::new();
        for &l in order.iter().skip(1) {
            let p = r.parent_of(l).unwrap_or(CHASSIS);
            children.entry(p).or_default().push(l);
        }
        // drives on joints: armature (the rotors) per joint
        let mut armature: HashMap<Id, f64> = HashMap::new();
        let mut motors: HashMap<Id, Motor> = HashMap::new();
        for d in &r.drives {
            let Some(m) = lib.motor(&d.motor) else { continue };
            let g = match d.target {
                DriveTarget::Joint { joint, spool_radius } => {
                    let j = r.joint(joint).unwrap();
                    if j.kind == JointKind::Slide { d.ratio / spool_radius.max(1e-4) } else { d.ratio }
                }
                DriveTarget::Shaft { .. } => d.ratio,
            };
            let mo = Motor::new(m.constants(), d.count as f64, g, d.efficiency, d.stator_limit, d.supply_limit);
            if let DriveTarget::Joint { joint, .. } = d.target { *armature.entry(joint).or_default() += mo.reflected_inertia(); }
            motors.insert(d.id, mo);
        }
        let weighed = r.mass_scale();
        fn body(x: &mut String, r: &Robot, id: Id, parent_origin: V3, children: &HashMap<Id, Vec<Id>>, armature: &HashMap<Id, f64>, origin_of: &dyn Fn(Id) -> V3, scene: &Scene, weighed: f64, bore_diameter: f64) {
            let l = r.link(id).unwrap();
            let o = origin_of(id);
            let rel = sub(o, parent_origin);
            if id == CHASSIS {
                let q = axis_angle([0.0, 0.0, 1.0], scene.start[2]);
                let _ = write!(x, "<body name=\"l{id}\" pos=\"{} {} 0\" quat=\"{}\">", f(scene.start[0]), f(scene.start[1]), q4(q));
                if scene.mode != Mode::Bench { let _ = write!(x, "<freejoint name=\"root\"/>"); }
            } else {
                let _ = write!(x, "<body name=\"l{id}\" pos=\"{}\">", v3(rel));
                if let Some(j) = r.joint_of(id) {
                    let t = match j.kind { JointKind::Hinge => Some("hinge"), JointKind::Slide => Some("slide"), JointKind::Fixed => None };
                    if let Some(t) = t {
                        let range = j.range.map_or(String::new(), |[a, b]| format!(" limited=\"true\" range=\"{} {}\"", f(a), f(b)));
                        let arm = armature.get(&j.id).copied().unwrap_or(0.0) + 1e-4;
                        let _ = write!(x, "<joint name=\"j{}\" type=\"{t}\" axis=\"{}\" pos=\"0 0 0\"{range} damping=\"{}\" frictionloss=\"{}\" armature=\"{}\"/>", j.id, v3(j.axis), f(j.damping + 0.01), f(j.friction), f(arm));
                    }
                }
            }
            let mass = if id == CHASSIS { l.mass_or_estimate() } else { l.mass_or_estimate() } * weighed;
            let (mut com, it) = link_inertia(&l.shapes, mass, o);
            if id == CHASSIS { com[2] = r.frame.chassis_com_height; }
            let _ = write!(x, "<inertial pos=\"{}\" mass=\"{}\" fullinertia=\"{} {} {} {} {} {}\"/>", v3(sub(com, o)), f(mass.max(1e-3)),
                f(it[0].max(1e-6)), f(it[4].max(1e-6)), f(it[8].max(1e-6)), f(it[1]), f(it[2]), f(it[5]));
            for (si, s) in l.shapes.iter().enumerate() {
                let (t, size) = match &s.kind {
                    ShapeKind::Box { size } => ("box", format!("size=\"{}\"", v3(scale(*size, 0.5)))),
                    ShapeKind::Cylinder { radius, length } => ("cylinder", format!("size=\"{} {}\"", f(*radius), f(length / 2.0))),
                    ShapeKind::Sphere { radius } => ("sphere", format!("size=\"{}\"", f(*radius))),
                    ShapeKind::Hull { .. } => ("mesh", format!("mesh=\"h{id}_{si}\"")),
                };
                // CAD hulls touch pieces and the field but not the carpet: the drivetrain stands
                // the robot up, and a swerve module's tread in the CAD sits right on the floor
                let hull = matches!(s.kind, ShapeKind::Hull { .. });
                // a robot held still never pushes on the running carpet (it would hold it still too)
                let floor = if scene.carpet_speed != 0.0 { 0 } else { BIT_CARPET };
                let (ct, ca, fr) = match (s.role, l.collision) {
                    (ShapeRole::Ghost, _) | (_, Collision::None) => (0, 0, 0.5),
                    (ShapeRole::Bumper, _) => (BIT_ROBOT, floor | BIT_PIECE | BIT_FIELD, 0.1),
                    _ if hull => (BIT_ROBOT, BIT_PIECE | BIT_FIELD, 0.5),
                    _ => (BIT_ROBOT, floor | BIT_PIECE | BIT_FIELD, 0.5),
                };
                let color = s.color.clone().unwrap_or_else(|| l.color.clone());
                let ct = if ct == BIT_ROBOT && matches!(&s.kind, ShapeKind::Box { size }
                    if size.iter().filter(|&&d| d > bore_diameter).count() >= 2) {
                    crate::piece::BIT_PANEL
                } else { ct };
                let _ = write!(x, "<geom name=\"g{id}_{si}\" type=\"{t}\" {size} pos=\"{}\" quat=\"{}\" contype=\"{ct}\" conaffinity=\"{ca}\" friction=\"{fr} 0.005 0.0001\" rgba=\"{}\" mass=\"0\"/>",
                    v3(sub(s.pose.pos, o)), q4(s.pose.quat), rgba(&color, 1.0));
            }
            if id == CHASSIS && scene.mode != Mode::Bench {
                if let Some(dt) = &r.drivetrain {
                    let rad = library::Library::builtin().wheel(&dt.wheel).map_or(0.0508, |w| w.radius());
                    for (k, p) in dt.module_positions(&r.frame).iter().enumerate() {
                        let _ = write!(x, "<geom name=\"wheel{k}\" type=\"sphere\" size=\"{}\" pos=\"{} {} {}\" contype=\"{}\" conaffinity=\"{}\" condim=\"1\" priority=\"2\" friction=\"0 0 0\" mass=\"0\" rgba=\"0.1 0.1 0.1 1\"/>",
                            f(rad), f(p[0]), f(p[1]), f(rad), BIT_WHEEL, BIT_CARPET | BIT_FIELD);
                    }
                }
            }
            if let Some(cs) = children.get(&id) {
                for &c in cs { body(x, r, c, o, children, armature, origin_of, scene, weighed, bore_diameter); }
            }
            let _ = write!(x, "</body>");
        }
        let bore_diameter = lib.pieces.iter().filter_map(|p| match p.shape {
            library::PieceShape::Tube { inner_d_in, .. } => Some(inner_d_in * library::IN), _ => None,
        }).fold(0., f64::max);
        body(&mut x, r, CHASSIS, [0.0; 3], &children, &armature, &origin_of, &scene, weighed, bore_diameter);

        // pieces
        let mut kinds: Vec<PieceKind> = Vec::new();
        let mut spawns: Vec<Spawn> = scene.pieces.clone();
        if let (Some(g), true) = (&game, scene.game_pieces) {
            for s in &g.pieces {
                let Some(lp) = lib.piece(&s.piece) else { continue };
                let k = PieceKind::from_library(lp);
                let (_, lay) = k.resting();
                let quat = if s.upright { axis_angle([0.0, 0.0, 1.0], s.yaw_deg.to_radians()) } else { qmul(axis_angle([0.0, 0.0, 1.0], s.yaw_deg.to_radians()), lay) };
                spawns.push(Spawn { piece: s.piece.clone(), pos: s.pos, quat, lin: [0.0; 3], ang: [0.0; 3] });
            }
            // pieces the feeders will hand out, parked until then
            for fd in &g.feeders { for _ in 0..fd.stock.min(64) { spawns.push(Spawn { piece: fd.piece.clone(), pos: [0.0, 0.0, -50.0], quat: QI, lin: [0.0; 3], ang: [0.0; 3] }); } }
        }
        let mut piece_kind_idx = Vec::new();
        for (i, s) in spawns.iter().enumerate() {
            let ki = match kinds.iter().position(|k| k.id == s.piece) {
                Some(k) => k,
                None => {
                    let Some(lp) = lib.piece(&s.piece) else { anyhow::bail!("no game piece '{}' in the library", s.piece) };
                    kinds.push(PieceKind::from_library(lp));
                    kinds.len() - 1
                }
            };
            piece_kind_idx.push(ki);
            let friction = match kinds[ki].surface.as_str() { "pvc" => 0.45, "playground-rubber" => 0.8, "foam" => 0.7, _ => 0.6 };
            // a parked piece is compiled at its own parking spot: a store of dozens all at one
            // point would hand MuJoCo every pair of them to collide at load
            let (pos, quat) = if s.pos[2] < -10.0 { (park_spot(i, &kinds[ki]), kinds[ki].resting().1) } else { (s.pos, s.quat) };
            x.push_str(&kinds[ki].mjcf(&format!("p{i}"), pos, quat, friction));
        }
        x.push_str("</worldbody><equality>");
        for j in &r.joints {
            if let Some(fl) = &j.follows {
                let _ = write!(x, "<joint joint1=\"j{}\" joint2=\"j{}\" polycoef=\"0 {} 0 0 0\" solref=\"0.005 1\"/>", j.id, fl.joint, f(fl.ratio));
            }
        }
        x.push_str("</equality><actuator>");
        for d in &r.drives {
            if let DriveTarget::Joint { joint, .. } = d.target {
                let Some(m) = motors.get(&d.id) else { continue };
                if r.joint(joint).is_some_and(|j| j.kind != JointKind::Fixed) {
                    let _ = write!(x, "<general name=\"d{}\" joint=\"j{joint}\" gainprm=\"{}\" biastype=\"affine\" biasprm=\"0 0 {}\" ctrllimited=\"true\" ctrlrange=\"-16 16\"/>", d.id, f(m.gain()), f(-m.slope()));
                }
            }
        }
        x.push_str("</actuator></mujoco>");
        // empty sections MuJoCo dislikes
        let x = x.replace("<equality></equality>", "").replace("<actuator></actuator>", "");

        let mut engine = Engine::from_xml(&x)?;
        let mjcf = x.clone();

        // ---- runtime tables ----
        let body_of = |e: &Engine, id: Id| e.id(Obj::Body, &format!("l{id}")).unwrap();
        let links: Vec<LinkRt> = order.iter().map(|&id| LinkRt { id, body: body_of(&engine, id), origin: origin_of(id) }).collect();
        let robot_bodies: Vec<usize> = links.iter().map(|l| l.body).collect();
        let sensors: Vec<SensorRt> = r.sensors.iter().filter_map(|x| match x {
            Sensor::BeamBreak { name, link, from, to } => {
                let o = origin_of(*link);
                Some(SensorRt { name: name.clone(), kind: SensorKind::Beam { link: links.iter().position(|l| l.id == *link).unwrap_or(0), from: sub(*from, o), to: sub(*to, o) }, on: false })
            }
            Sensor::LimitSwitch { name, joint, at, band, .. } => {
                let jnt = engine.id(Obj::Joint, &format!("j{joint}"))?;
                Some(SensorRt { name: name.clone(), kind: SensorKind::Limit { jnt, at: *at, band: *band }, on: false })
            }
        }).collect();
        // the robot's solid geoms, for soft pieces' contact
        let mut robot_geoms: Vec<(usize, usize)> = vec![];
        for (li_, lr) in links.iter().enumerate() {
            let Some(l) = r.link(lr.id) else { continue };
            if l.collision == Collision::None { continue; }
            for (si, s) in l.shapes.iter().enumerate() {
                if s.role == ShapeRole::Ghost { continue; }
                if let Some(g) = engine.id(Obj::Geom, &format!("g{}_{si}", l.id)) { robot_geoms.push((g, li_)); }
            }
        }
        let li = |id: Id| links.iter().position(|l| l.id == id).unwrap_or(0);
        let mut joints: Vec<JointRt> = Vec::new();
        for j in &r.joints {
            if j.kind == JointKind::Fixed { continue; }
            let Some(jnt) = engine.id(Obj::Joint, &format!("j{}", j.id)) else { continue };
            joints.push(JointRt { id: j.id, jnt, kind: j.kind, range: j.range, followers: vec![], spring: j.spring.clone() });
        }
        for j in &r.joints {
            if let Some(fl) = &j.follows {
                let Some(fj) = engine.id(Obj::Joint, &format!("j{}", j.id)) else { continue };
                if let Some(lead) = joints.iter_mut().find(|x| x.id == fl.joint) { lead.followers.push((fj, fl.ratio)); }
            }
        }
        // set the starting positions
        for j in &r.joints {
            if j.kind == JointKind::Fixed { continue; }
            if let Some(jnt) = engine.id(Obj::Joint, &format!("j{}", j.id)) {
                let lead = j.follows.as_ref().and_then(|fl| r.joint(fl.joint)).map(|l| l.initial * j.follows.as_ref().unwrap().ratio);
                engine.set_q(jnt, lead.unwrap_or(j.initial));
            }
        }
        let root_joint = engine.id(Obj::Joint, "root");
        engine.forward();
        let mdiag = engine.mass_diag();

        let mut shafts: Vec<ShaftRt> = r.shafts.iter().map(|s| ShaftRt { id: s.id, omega: 0.0, angle: 0.0, inertia: s.inertia, drag: s.drag, torque: 0.0, stiffness: 0.0, mount: None, omega_before: 0.0, driven_step: false }).collect();
        let mut rollers = Vec::new();
        for x in &r.rollers {
            let Some(si) = shafts.iter().position(|s| s.id == x.shaft) else { continue };
            let link_id = r.shaft(x.shaft).map_or(CHASSIS, |s| s.link);
            let wheel_id = scene.wheel_override.clone().unwrap_or_else(|| x.wheel.clone());
            let wheel = lib.wheel(&wheel_id).or_else(|| lib.wheel("am-compliant-4in-60a")).unwrap();
            let radius = if scene.wheel_override.is_some() { wheel.radius() } else { x.radius(lib) };
            // the Bench is for contact: every roller touches there (D3)
            let full = scene.mode == Mode::Bench || r.mechanism_of_link(link_id).is_none_or(|m| project.fidelity(m) == Fidelity::Full);
            let surface_kind = match wheel.build { library::WheelBuild::Omni => RollerKind::Omni, library::WheelBuild::Mecanum => RollerKind::Mecanum, _ => x.kind };
            let edits = r.mechanism_of_link(link_id).and_then(|m| m.template.as_ref())
                .filter(|_| scene.wheel_override.is_none()).map(|t| t.wheel_edits.clone()).unwrap_or_default();
            let section = library::profile::Section::new(wheel, &edits);
            let k_area = section.stiffness(wheel, &edits);
            let mean_support = section.mean_support();
            let section = (section.cad.is_some() || section.irregular).then(|| std::sync::Arc::new(section));
            let friction = kinds.iter().map(|k| {
                if k.surface == "pvc" && let Some([s, d]) = edits.pvc_friction {
                    return (s.max(0.), d.clamp(0., s.max(0.)));
                }
                lib.friction(&wheel.tread, &k.surface)
            }).collect::<Vec<_>>();
            let (mu_s, mu_k) = friction.first().copied().unwrap_or((0., 0.));
            let surface = RollerSurface { section, mean_support, radius, width: x.width, k_area, mu_static: mu_s, mu_sliding: mu_k, kind: surface_kind, loss: 0.2, slices: RollerSurface::slices_for(x.width) };
            // the roller's own inertia: a wheel of about this mass
            let m_w = 0.12 * (radius / 0.0508).powi(2) * (x.width / 0.0254).max(0.5);
            shafts[si].inertia += 0.5 * m_w * radius * radius * x.ratio * x.ratio;
            let o = origin_of(link_id);
            rollers.push(RollerRt { id: x.id, shaft: si, ratio: x.ratio, link: li(link_id), center: sub(x.center, o), axis: norm(x.axis), surface, friction, full, wheel: wheel_id, radius });
        }
        let mut drives = Vec::new();
        for d in &r.drives {
            let Some(m) = motors.get(&d.id).cloned() else { continue };
            let (target, inertia) = match d.target {
                DriveTarget::Joint { joint, .. } => {
                    let Some(jr) = joints.iter().find(|j| j.id == joint) else { continue };
                    let Some(act) = engine.id(Obj::Actuator, &format!("d{}", d.id)) else { continue };
                    let mut inertia = mdiag.get(engine.dof(jr.jnt)).copied().unwrap_or(1.0);
                    for (fj, k) in &jr.followers { inertia += mdiag.get(engine.dof(*fj)).copied().unwrap_or(0.0) * k * k; }
                    (Target::Joint { joint: joints.iter().position(|j| j.id == joint).unwrap(), act }, inertia)
                }
                DriveTarget::Shaft { shaft } => {
                    let Some(si) = shafts.iter().position(|s| s.id == shaft) else { continue };
                    shafts[si].inertia += m.reflected_inertia();
                    (Target::Shaft { shaft: si }, shafts[si].inertia)
                }
            };
            drives.push(DriveRt { id: d.id, name: d.name.clone(), motor: m, target, control: d.control.clone(), state: control::State::default(), out: Default::default(), inertia, brake: d.brake, was_run: false });
        }
        let mechs = r.mechanisms.iter().map(|m| {
            let full = scene.mode == Mode::Bench || project.fidelity(m) == Fidelity::Full;
            let pickup = m.pickup.as_ref().map(|p| {
                let o = origin_of(p.link);
                (li(p.link), Pose::new(sub(p.center, o), p.quat), p.size, p.drive, p.pieces.clone(), p.acquire_time)
            });
            let holders = m.holders.iter().map(|h| {
                let o = origin_of(h.link);
                HolderRt { link: li(h.link), pose: Pose::new(sub(h.pose.pos, o), h.pose.quat), release: h.release.clone(), piece: None, from: None }
            }).collect();
            let pass = m.pass.as_ref().and_then(|p| Some(PassRt { to: r.mechanisms.iter().position(|x| Some(x.id) == p.to && x.id != m.id)?, every: p.every.max(0.0), drive: p.drive }));
            MechRt { id: m.id, full, pickup, holders, dwell: HashMap::new(), pass, wait: 0.0, flows: matches!(m.kind, MechKind::Hopper | MechKind::Indexer) }
        }).collect();
        let pieces: Vec<PieceRt> = spawns.iter().enumerate().map(|(i, s)| {
            let jnt = engine.id(Obj::Joint, &format!("p{i}")).unwrap();
            let body = engine.id(Obj::Body, &format!("p{i}")).unwrap();
            let parked = s.pos[2] < -10.0;
            let geom = if kinds[piece_kind_idx[i]].soft() { (0..engine.ngeom()).find(|g| engine.geom_body(*g) == body) } else { None };
            PieceRt { kind: piece_kind_idx[i], jnt, body, at: if parked { PieceWhere::Parked } else { PieceWhere::Free }, counted_on_field: false, shown: Pose::new(s.pos, s.quat), park: park_spot(i, &kinds[piece_kind_idx[i]]), soft_geom: geom, collides: !parked, loose_until: 0.0, leaving: None }
        }).collect();
        for (i, s) in spawns.iter().enumerate() {
            if pieces[i].at == PieceWhere::Parked {
                engine.set_free(pieces[i].jnt, pieces[i].park, kinds[pieces[i].kind].resting().1, [0.0; 3], [0.0; 3]);
                engine.set_stored(pieces[i].body, true);
            } else { engine.set_free(pieces[i].jnt, s.pos, s.quat, s.lin, s.ang); }
        }
        let drive = match (&r.drivetrain, scene.mode) {
            (Some(d), Mode::Field | Mode::Carpet | Mode::TestDrive) => {
                let m = lib.motor(&d.motor).ok_or_else(|| anyhow::anyhow!("no motor {}", d.motor))?;
                let wheel_r = lib.wheel(&d.wheel).map_or(0.0508, |w| w.radius());
                let mo = Motor::new(m.constants(), 1.0, d.ratio, 0.93, d.stator_limit, d.supply_limit);
                Some(swerve::Drive::new(d.kind, d.module_positions(&r.frame), mo, wheel_r, d.mu, d.max_speed, d.max_turn))
            }
            _ => None,
        };
        let field_wheels = if environment.is_some() {
            drive.iter().flat_map(|d| 0..d.pts.len()).map(|i| engine.id(Obj::Geom, &format!("wheel{i}")).unwrap()).collect()
        } else { vec![] };
        // the step must resolve the stiffest roller contact (D4)
        for x in &rollers {
            if !x.full { continue; }
            for k in &kinds {
                let d: f64 = 0.01;
                let w = x.surface.width;
                let kk = 1.5 * x.surface.k_area * w * (4.0 / 3.0) * (2.0 * x.surface.radius).sqrt() * d.sqrt();
                let wn = (kk / k.mass).sqrt();
                if wn * dt > 0.5 {
                    warnings.push(format!("{} on {} is stiff for this step size ({:.0} Hz would be safer)", x.wheel, k.name, wn / 0.5 / std::f64::consts::TAU * std::f64::consts::TAU));
                }
            }
        }
        let climbers = r.mechanisms.iter().filter(|m| matches!(m.kind, MechKind::Climber | MechKind::Hook) && m.template.is_some()).filter_map(|m| {
            let link = links.iter().position(|l| Some(&l.id) == m.links.last())?;
            Some(ClimberRt { link, tip: sub(templates::tip(r, m), links[link].origin), holding: None })
        }).collect();
        engine.forward();
        let belt = engine.id(Obj::Joint, "belt");
        let root_body = links[0].body;
        let feeders = game.as_ref().map_or(vec![], |g| g.feeders.iter().map(|f| FeederRt { last: -10.0, left: f.stock, piece: None }).collect());
        let n_zones = game.as_ref().map_or(0, |g| g.zones.len());
        let mut cmd = Commands::default();
        for d in &r.drives {
            if let DriveTarget::Joint { joint, .. } = d.target {
                if let Some(j) = r.joint(joint) { cmd.targets.insert(d.id, j.initial); }
            }
        }
        Ok(World {
            engine, lib: lib.clone(), project: project.clone(), scene, game: game.map(std::sync::Arc::new), dt, time: 0.0, cmd, bus: Bus::new(r.electrical.clone()),
            active_position: r.starting_preset().map(|p| p.id), reef_target: None, reef_velocity: [0.;3],
            warnings, matched: Match { filled: vec![0; n_zones], ..Default::default() }, mjcf,
            roller_load: vec![0.; pieces.len()],
            links, joints, drives, shafts, rollers, mechs, kinds, pieces, feeders, drive, field_wheels, root_body, root_joint,
            bristles: Bristles::new(), contacts: vec![], contact_bodies: vec![], robot_bodies, robot_geoms, sensors, climbers, belt, card: None, settle: HashMap::new(),
        })
    }

    pub fn test_drive(project: &Project, lib: &Library, selected: &str) -> anyhow::Result<Self> {
        Self::practice(project, lib, selected, None)
    }

    pub fn practice(project: &Project, lib: &Library, selected: &str, field: Option<&GamePack>) -> anyhow::Result<Self> {
        // MuJoCo body shapes are fixed at compile time. Keep one body of each kind off
        // the carpet so changing the piece leaves the live drivetrain and controllers alone.
        let mut scene = field.map_or_else(Scene::carpet, Scene::field);
        scene.mode = Mode::TestDrive;
        scene.game_pieces = false;
        if let Some(start) = field.and_then(|g| g.practice_start.as_ref()) {
            scene.start = [start.pos[0], start.pos[1], start.yaw_deg.to_radians()];
        }
        scene.pieces = lib.pieces.iter().map(|p| Spawn {
            piece: p.id.clone(), pos: [0.0, 0.0, -50.0], quat: QI, lin: [0.0; 3], ang: [0.0; 3],
        }).collect();
        let mut project = project.clone();
        let fidelity_override = project.force_fidelity.take();
        for m in &mut project.robot.mechanisms {
            m.fidelity = match m.kind {
                MechKind::Claw | MechKind::Intake => Fidelity::Full,
                _ => fidelity_override.unwrap_or(m.fidelity),
            };
        }
        if let Some(preset) = project.robot.starting_preset() {
            for (joint, value) in project.robot.position_targets(preset) {
                if let Some(j) = project.robot.joint_mut(joint) { j.initial = value; }
            }
        }
        let mut world = Self::new(&project, lib, scene)?;
        if !lib.pieces.is_empty() {
            anyhow::ensure!(world.place_practice_piece(selected), "Unknown practice piece '{selected}'");
        }
        Ok(world)
    }

    pub fn place_practice_piece(&mut self, id: &str) -> bool {
        self.place_piece(id, TubeOrientation::Crosswise, None)
    }

    /// Place one free body on the carpet or present it to the mouth of a moving claw.
    pub fn place_piece(&mut self, id: &str, tube: TubeOrientation, claw: Option<Id>) -> bool {
        if self.scene.mode != Mode::TestDrive { return false; }
        let Some(active) = self.pieces.iter().position(|p| self.kinds[p.kind].id == id) else { return false };
        // A placement can arrive between steps. Read the integrated pose, including the last turn.
        self.engine.forward();
        let chassis = self.chassis_pose();
        let yaw = quat_to_euler(chassis.quat)[2];
        let forward = [yaw.cos(), yaw.sin(), 0.0];
        let along = |pos| dot(sub(pos, chassis.pos), forward);
        let bumper = self.project.robot.frame.length / 2.0 + self.project.robot.frame.bumper_thickness;
        let mut reach = bumper;
        for &(g, _) in &self.robot_geoms {
            reach = reach.max(along(self.engine.geom_pos(g)) + self.engine.geom_rbound(g));
        }
        for r in &self.rollers {
            reach = reach.max(along(self.link_pose(r.link).apply(r.center)) + r.radius);
        }
        let kind = &self.kinds[self.pieces[active].kind];
        let (height, resting) = match (kind.shape, tube) {
            (crate::piece::Shape::Tube { half, .. }, TubeOrientation::Upright) => (half, QI),
            (crate::piece::Shape::Tube { r, .. }, TubeOrientation::EndOn) => (r, axis_angle([0., 1., 0.], std::f64::consts::FRAC_PI_2)),
            _ => kind.resting(),
        };
        let mut pos = add(chassis.pos, scale(forward, reach + kind.bound() + 0.25));
        pos[2] = height + 0.002;
        let orientation = qmul(axis_angle([0.0, 0.0, 1.0], yaw), resting);
        let mut velocity = [0.0; 3];
        if let Some(id) = claw {
            let Some(mech) = self.project.robot.mechanism(id).filter(|m| m.kind == MechKind::Claw) else { return false };
            let Some(pickup) = self.mechs.iter().find(|m| m.id == id).and_then(|m| m.pickup.as_ref()) else { return false };
            let link = self.link_pose(pickup.0);
            let mouth = link.mul(&pickup.1);
            let outward = mouth.rotate([1., 0., 0.]);
            let mut plane = 0.0;
            let mut count = 0;
            for roller in self.rollers.iter().filter(|r| mech.links.contains(&self.links[r.link].id)) {
                plane += dot(sub(self.link_pose(roller.link).apply(roller.center), mouth.pos), outward);
                count += 1;
            }
            if count == 0 { return false; }
            let local = Pose::new([0.; 3], orientation).inverse().rotate(outward);
            let extent = match kind.shape {
                crate::piece::Shape::Tube { r, half, .. } | crate::piece::Shape::Cylinder { r, half } =>
                    half * local[2].abs() + r * local[0].hypot(local[1]),
                crate::piece::Shape::Sphere { r } => r,
                crate::piece::Shape::Box { half } => dot(half, local.map(f64::abs)),
            };
            pos = add(mouth.pos, scale(outward, plane / f64::from(count) + extent));
            // A hand feed ends here. From this instant only inertia, gravity and contact act.
            velocity = sub(self.engine.velocity_at(self.links[pickup.0].body, pos).0, scale(outward, 0.65));
        }

        for mech in &mut self.mechs {
            mech.dwell.clear();
            for holder in &mut mech.holders { holder.piece = None; holder.from = None; }
        }
        self.bristles.clear();
        self.settle.clear();
        self.matched.filled.fill(0);
        for c in &mut self.climbers { c.holding = None; }
        self.contacts.clear();
        self.contact_bodies.clear();
        for (i, p) in self.pieces.iter_mut().enumerate() {
            p.counted_on_field = false;
            p.loose_until = 0.0;
            if i == active {
                p.at = PieceWhere::Free;
                p.shown = Pose::new(pos, orientation);
            } else {
                p.at = PieceWhere::Parked;
                p.shown = Pose::new(p.park, self.kinds[p.kind].resting().1);
            }
            self.engine.set_free(p.jnt, p.shown.pos, p.shown.quat, if i == active { velocity } else { [0.0; 3] }, [0.0; 3]);
            p.collides = i == active;
            self.engine.set_stored(p.body, !p.collides);
        }
        self.engine.forward();
        if !self.sensors.is_empty() { self.read_sensors(); }
        true
    }

    fn link_pose(&self, li: usize) -> Pose {
        let b = self.links[li].body;
        Pose::new(self.engine.body_pos(b), self.engine.body_quat(b))
    }

    /// Copies what it can from an older world after an edit (D: edit while it runs): the robot's
    /// place, joint positions, roller speeds and the pieces.
    pub fn carry_from(&mut self, old: &World) {
        self.active_position = old.active_position.filter(|id| self.project.robot.controls.presets.iter().any(|p| p.id == *id));
        if let (Some(a), Some(b)) = (self.root_joint, old.root_joint) {
            let (p, q) = old.engine.free_pose(b);
            let (lv, av) = old.engine.free_vel(b);
            self.engine.set_free(a, p, q, lv, av);
        }
        for j in &self.joints {
            if let Some(o) = old.joints.iter().find(|x| x.id == j.id) {
                self.engine.set_q(j.jnt, old.engine.q(o.jnt));
                self.engine.set_qd(j.jnt, old.engine.qd(o.jnt));
                for (k, (fj, _)) in j.followers.iter().enumerate() {
                    if let Some((ofj, _)) = o.followers.get(k) { self.engine.set_q(*fj, old.engine.q(*ofj)); }
                }
            }
        }
        for s in &mut self.shafts { if let Some(o) = old.shafts.iter().find(|x| x.id == s.id) { s.omega = o.omega; s.omega_before = o.omega; s.angle = o.angle; } }
        if self.pieces.len() == old.pieces.len() {
            for (i, p) in self.pieces.iter_mut().enumerate() {
                let o = &old.pieces[i];
                let (pos, q) = old.engine.free_pose(o.jnt);
                let (lv, av) = old.engine.free_vel(o.jnt);
                self.engine.set_free(p.jnt, pos, q, lv, av);
                p.at = if matches!(o.at, PieceWhere::Held { .. }) { PieceWhere::Free } else { o.at };
                p.shown = o.shown;
                p.counted_on_field = o.counted_on_field;
                if self.scene.mode == Mode::TestDrive && let PieceWhere::Held { mech } = o.at {
                    let slot = old.mechs.iter().find(|m| m.id == mech)
                        .and_then(|m| m.holders.iter().position(|h| h.piece == Some(i)));
                    let holder = self.mechs.iter_mut().find(|m| m.id == mech && !m.full)
                        .and_then(|m| m.holders.get_mut(slot?));
                    if let Some(holder) = holder {
                        holder.piece = Some(i);
                        p.at = o.at;
                    } else {
                        self.engine.set_free(p.jnt, o.shown.pos, o.shown.quat, [0.0; 3], [0.0; 3]);
                    }
                }
            }
        }
        self.cmd = old.cmd.clone();
        self.time = old.time;
        self.matched = old.matched.clone();
        self.card = old.card.clone();
        if self.climbers.len() == old.climbers.len() { for (c, o) in self.climbers.iter_mut().zip(&old.climbers) { c.holding = o.holding; } }
        if self.matched.filled.len() != self.game.as_ref().map_or(0, |g| g.zones.len()) { self.matched.filled = vec![0; self.game.as_ref().map_or(0, |g| g.zones.len())]; }
        self.bus = Bus { cfg: self.bus.cfg.clone(), ..old.bus.clone() };
        self.engine.forward();
    }

    pub fn debug_drive(&self) -> String { self.drive.as_ref().map_or(String::new(), |d| format!("{:?}", d.modules.iter().map(|m| (m.down, m.slip, (m.w * 100.0).round() / 100.0, (m.angle*100.0).round()/100.0)).collect::<Vec<_>>())) }

    /// Changes the step size (tests, and the Bench's own rate).
    pub fn set_timestep(&mut self, dt: f64) { self.dt = dt; self.engine.set_timestep(dt); }

    pub fn drive_ids(&self) -> Vec<Id> { self.drives.iter().map(|d| d.id).collect() }

    /// Applies a gamepad button (D12): presets set targets, runs hold a value while pressed.
    pub fn button(&mut self, b: Button, down: bool) {
        let bindings = self.project.robot.controls.bindings.clone();
        for bind in bindings.iter().filter(|x| x.button == b) {
            match &bind.action {
                Action::Preset { preset } if down => {
                    if let Some(p) = self.project.robot.controls.presets.iter().find(|p| p.id == *preset) {
                        self.active_position = Some(p.id);
                        for t in &p.targets { self.cmd.targets.insert(t.drive, t.value); }
                    }
                }
                Action::Run { drive, value, until } => {
                    // a run that stops on a sensor doesn't start while the sensor already reads true
                    let tripped = until.as_ref().is_some_and(|u| self.sensor(u) == Some(true));
                    if down && !tripped { self.cmd.run.insert(*drive, *value); } else { self.cmd.run.remove(drive); }
                    match until { Some(u) if down => { self.cmd.until.insert(*drive, u.clone()); } _ => { self.cmd.until.remove(drive); } }
                    // running a drive backwards lets go of what its mechanism holds
                    if down && *value < 0.0 {
                        let mech = self.project.robot.mechanisms.iter().find(|m| m.pickup.as_ref().is_some_and(|p| p.drive == Some(*drive))).map(|m| m.id);
                        if let Some(m) = mech { self.cmd.release.push(m); }
                    }
                }
                Action::Release { mechanism } if down => self.cmd.release.push(*mechanism),
                _ => {}
            }
        }
    }

    pub fn reef_align(&mut self, right: bool, down: bool) {
        if !down {
            if self.reef_target.is_some_and(|t| t.right == right) { self.reef_target = None; }
            return;
        }
        if self.scene.mode != Mode::TestDrive { return; }
        let Some(game) = &self.game else { return };
        let robot = self.chassis_pose();
        let dist = |f: &crate::game::ReefFace| (f.center[0]-robot.pos[0]).hypot(f.center[1]-robot.pos[1]);
        if let Some(face) = game.reef_faces.iter().min_by(|a,b| dist(a).total_cmp(&dist(b))) {
            // Both Test drive views look downfield from the blue driver station.
            let (branch, yaw) = face.branch(0.0, right);
            self.reef_target = Some(ReefTarget { right, branch, heading: yaw });
            let (lin, ang) = self.engine.velocity_at(self.root_body,robot.pos);
            self.reef_velocity = [lin[0],lin[1],ang[2]];
        }
    }

    pub fn step(&mut self) {
        let dt = self.dt;
        self.engine.begin_step();
        if let Some(j) = self.belt { self.engine.set_qd(j, -self.scene.carpet_speed); }
        if !self.sensors.is_empty() { self.read_sensors(); }
        let bus_v = self.bus.voltage;
        let mut supply = 0.0;
        // between AUTO and TELEOP, and once a match is over, every output is off (in brake)
        let off = self.disabled();

        // ---- joint drives ----
        for i in 0..self.drives.len() {
            let Target::Joint { joint, act } = self.drives[i].target else { continue };
            let jr = &self.joints[joint];
            let mut bias = self.engine.bias(jr.jnt);
            for (fj, k) in &jr.followers { bias += self.engine.bias(*fj) * k; }
            let pl = control::Plant { kind: jr.kind, q: self.engine.q(jr.jnt), qd: self.engine.qd(jr.jnt), inertia: self.drives[i].inertia, bias, range: jr.range, bus: bus_v };
            let d = &mut self.drives[i];
            let held = self.cmd.run.get(&d.id).copied().filter(|_| !off);
            if off { d.state.started = false; d.state.integral = 0.0; }
            let positional = matches!(d.control, Control::Position { .. } | Control::Ideal);
            let volts = match held {
                Some(v) => {
                    d.was_run = true;
                    if matches!(d.control, Control::Velocity { .. }) { control::joint_volts(&d.control, &mut d.state, v, &pl, &d.motor, dt) } else { v }
                }
                None => {
                    if d.was_run && positional {
                        // a jog let go: hold where it is, the profile starting from here (it
                        // used to head back to the old target at full effort)
                        self.cmd.targets.insert(d.id, pl.q);
                        d.state.started = false;
                        d.state.integral = 0.0;
                    }
                    d.was_run = false;
                    if positional {
                        let target = self.cmd.targets.get(&d.id).copied().unwrap_or(pl.q);
                        control::joint_volts(&d.control, &mut d.state, target, &pl, &d.motor, dt)
                    } else {
                        // volts and speed loops rest at 0 V with nothing held (they used to be
                        // handed the joint's starting position, as volts or as a speed)
                        d.state.integral = 0.0;
                        0.0
                    }
                }
            };
            let volts = if off || self.bus.brownout || self.bus.tripped { 0.0 } else { volts.clamp(-bus_v, bus_v) };
            let coast = held.is_none() && (off || !positional) && !d.brake || self.bus.brownout || self.bus.tripped;
            // coasting, the controller passes no current: the volts match the back-EMF
            d.out = if coast { crate::motor::MotorOut { volts: d.motor.back_emf(pl.qd), ..Default::default() } } else { d.motor.torque(pl.qd, volts, bus_v) };
            supply += d.out.supply;
            self.engine.set_ctrl(act, d.out.volts);
        }
        // springs on joints
        self.engine.clear_joint_forces();
        for j in &self.joints {
            if let Some(s) = &j.spring { let q = self.engine.q(j.jnt); self.engine.add_joint_force(j.jnt, s.preload + s.stiffness * q); }
        }

        // ---- concept pickups and held pieces ----
        if self.concept() {
            // A body just moved between its holder and the physical world. Recompute
            // contacts at that pose before the force solve in step2.
            self.engine.begin_step();
        }

        // ---- roller contact ----
        self.roller_load.fill(0.);
        for s in &mut self.shafts { s.torque = 0.0; s.stiffness = 0.0; s.mount = None; }
        self.contacts.clear();
        self.contact_bodies.clear();
        let mut out = Vec::new();
        for ri in 0..self.rollers.len() {
            let rl = &self.rollers[ri];
            if !rl.full { continue; }
            let lp = self.link_pose(rl.link);
            let c = lp.apply(rl.center);
            let a = lp.rotate(rl.axis);
            let b = self.links[rl.link].body;
            let (lv, av) = self.engine.velocity_at(b, c);
            let spin = self.shafts[rl.shaft].omega * rl.ratio;
            let zero = lp.rotate(qrot(quat_from_to([0.,1.,0.], rl.axis), [1.,0.,0.]));
            let rs = RollerState { zero, phase: self.shafts[rl.shaft].angle * rl.ratio, center: c, axis: a, spin, lin: lv, ang: av };
            if self.shafts[rl.shaft].mount.is_none() { self.shafts[rl.shaft].mount = Some((b, a, rl.ratio)); }
            for (pi, p) in self.pieces.iter().enumerate() {
                if p.at != PieceWhere::Free { continue; }
                let (pos, q) = self.engine.free_pose(p.jnt);
                // most of a field's pieces are nowhere near: one distance and (rarely) a lookup
                if len(sub(pos, c)) > contact::reach(&rl.surface, &self.kinds[p.kind]) {
                    self.bristles.forget(ri as u32, pi as u32, 3 * rl.surface.slices);
                    continue;
                }
                let (lin, ang) = self.engine.velocity_at(p.body, pos);
                let ps = contact::PieceState { pos, mat: qmat(q), lin, ang };
                out.clear();
                let (mu_static, mu_sliding) = rl.friction[p.kind];
                let surface = RollerSurface { mu_static, mu_sliding, ..rl.surface.clone() };
                contact::roller_piece(&surface, &rs, &self.kinds[p.kind], &ps, dt, &mut self.bristles, ri as u32, pi as u32, &mut out);
                for sc in &out {
                    self.engine.push(p.body, sc.force, sc.point);
                    // the roller pushes back on its link, except its turn about its own axis,
                    // which goes to the shaft (and from there, what the shaft doesn't take up
                    // in speeding up, through its motor and bearings to the link: below)
                    let fr = neg(sc.force);
                    let arm = cross(sub(sc.point, c), fr);
                    let axial = dot(arm, a);
                    self.engine.push(b, fr, sc.point);
                    self.engine.torque(b, scale(a, -axial));
                    self.shafts[rl.shaft].torque += axial * rl.ratio;
                    if !sc.sliding {
                        // a gripping tread is a stiff spring against the shaft turning
                        let r = len(sub(sub(sc.point, c), scale(a, dot(sub(sc.point, c), a))));
                        self.shafts[rl.shaft].stiffness += 0.8 * sc.stiffness * r * r * rl.ratio * rl.ratio;
                    }
                    self.contacts.push(*sc);
                    self.contact_bodies.push((rl.id, pi));
                    self.roller_load[pi] += sc.normal_force;
                }
            }
        }

        // ---- soft pieces against the robot's rigid shapes (M5) ----
        // The robot's shapes as spheres, and a box round them all, once a step: a field can hold
        // hundreds of soft pieces, nearly all of them nowhere near the robot. A piece's bristles
        // against robot shape `gi` are keyed (SOFT, gi, piece), so one lookup says it has none.
        const SOFT: u32 = u32::MAX;
        let spheres: Vec<(V3, f64)> = self.robot_geoms.iter().map(|(g, _)| (self.engine.geom_pos(*g), self.engine.geom_rbound(*g))).collect();
        let (lo, hi) = spheres.iter().fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), (c, r)| {
            (std::array::from_fn(|i| lo[i].min(c[i] - r)), std::array::from_fn(|i| hi[i].max(c[i] + r)))
        });
        for pi in 0..self.pieces.len() {
            let Some(pg) = self.pieces[pi].soft_geom else { continue };
            if self.pieces[pi].at != PieceWhere::Free || self.pieces[pi].leaving.is_some() { continue; }
            let pb = self.pieces[pi].body;
            let kind = &self.kinds[self.pieces[pi].kind];
            let (mu_s, mu_k) = match kind.surface.as_str() { "playground-rubber" => (0.9, 0.7), "foam" => (0.8, 0.65), _ => (0.5, 0.4) };
            let (pc, pr) = (self.engine.geom_pos(pg), self.engine.geom_rbound(pg));
            if (0..3).any(|i| pc[i] + pr < lo[i] || pc[i] - pr > hi[i]) {
                self.bristles.forget(SOFT, pi as u32, spheres.len());
                continue;
            }
            for gi in 0..self.robot_geoms.len() {
                let (g, li_) = self.robot_geoms[gi];
                let key = (SOFT, gi as u16, pi as u32);
                if len(sub(spheres[gi].0, pc)) > pr + spheres[gi].1 { self.bristles.remove(&key); continue; }
                let Some((d, _, on_robot)) = self.engine.geom_distance(pg, g, 0.001) else { self.bristles.remove(&key); continue };
                if d >= 0.0 { self.bristles.remove(&key); continue; }
                let away = sub(pc, on_robot);
                if len(away) < 1e-9 { continue; }
                let n = norm(away);
                let lb = self.links[li_].body;
                let (vr, _) = self.engine.velocity_at(lb, on_robot);
                let (vp, _) = self.engine.velocity_at(pb, on_robot);
                let b = self.bristles.get_or_insert(key);
                let Some(c) = contact::soft_rigid(&self.kinds[self.pieces[pi].kind], -d, n, on_robot, sub(vr, vp), mu_s, mu_k, dt, b) else { continue };
                self.engine.push(pb, c.force, c.point);
                self.engine.push(lb, neg(c.force), c.point);
                self.contacts.push(c);
                self.contact_bodies.push((0, pi));
            }
        }

        // ---- roller shafts and their motors ----
        for i in 0..self.drives.len() {
            let Target::Shaft { shaft } = self.drives[i].target else { continue };
            let d = &mut self.drives[i];
            let s = &mut self.shafts[shaft];
            let command = self.cmd.run.get(&d.id).copied().filter(|_| !off);
            let value = command.unwrap_or(0.0);
            let hold = self.project.robot.controls.roller_hold_amps.get(&d.id).copied().unwrap_or(0.0);
            let holding = command.is_none() && !off && hold != 0.0 && !self.bus.brownout && !self.bus.tripped;
            let volts = if holding {
                d.state.integral = 0.0;
                d.motor.back_emf(s.omega) + hold * d.motor.c.r
            } else {
                control::shaft_volts(&d.control, &mut d.state, value, s.omega, dt, &d.motor)
            };
            let regulating = holding && volts.abs() < bus_v;
            let volts = if self.bus.brownout || self.bus.tripped { 0.0 } else { volts.clamp(-bus_v, bus_v) };
            let coast = value == 0.0 && !holding && !d.brake;
            d.out = if coast { Default::default() } else { d.motor.torque(s.omega, volts, bus_v) };
            supply += d.out.supply;
            let kd = if d.out.limited || coast || regulating { 0.0 } else { d.motor.slope() };
            s.omega = shaft_speed(s, d.out.torque, kd, dt);
            s.driven_step = true;
        }
        for s in &mut self.shafts {
            // a shaft with no motor (an idler) turns with what the pieces do to it, and its drag
            if !s.driven_step { s.omega = shaft_speed(s, 0.0, 0.0, dt); }
            s.driven_step = false;
            s.angle += s.omega * dt;
            // what the shaft didn't take up in speeding up went through its motor and bearings
            // into the link it's on: a stalled roller holding a piece twists its arm
            if let Some((body, axis, ratio)) = s.mount {
                let react = s.torque - s.inertia.max(1e-7) * (s.omega - s.omega_before) / dt;
                if ratio != 0.0 { self.engine.torque(body, scale(axis, react / ratio)); }
            }
            s.omega_before = s.omega;
        }

        // ---- the drivetrain ----
        if let (Some(_), Some(root)) = (&self.drive, self.root_joint) {
            let (pos, q) = self.engine.free_pose(root);
            let yaw = quat_to_euler(q)[2];
            let mass = self.engine.subtree_mass(self.root_body);
            let com = self.engine.subtree_com(self.root_body);
            let (lin, ang) = self.engine.velocity_at(self.root_body, com);
            let mut iz = 0.0;
            for &b in &self.robot_bodies {
                let (inr, m) = self.engine.body_inertia(b);
                for k in 0..3 { iz += inr[k] * m[6 + k] * m[6 + k]; }
                let c = self.engine.body_com(b);
                iz += self.engine.body_mass(b) * ((c[0] - com[0]).powi(2) + (c[1] - com[1]).powi(2));
            }
            let pose = Pose::new(pos, q);
            let drv = self.drive.as_mut().unwrap();
            let mut down: Vec<bool> = drv.pts.iter().map(|p| pose.apply([p[0], p[1], 0.0])[2] < 0.012).collect();
            if !self.field_wheels.is_empty() && down.contains(&false) { self.engine.wheel_support(&self.field_wheels, &mut down); }
            let mut c = if off { [0.0; 3] } else { self.cmd.drive };
            if let Some(target) = self.reef_target.filter(|_| !off) {
                let [dx,dy,turn] = target.error(&self.project.robot,self.active_position,pos,yaw);
                let dist = dx.hypot(dy).max(0.001);
                let gain = 2.3_f64.min(1.5 / dist).min((1.8 / dist).sqrt());
                let previous = self.reef_velocity;
                let dv = [dx * gain - previous[0], dy * gain - previous[1]];
                let slew = (1.4 * dt / dv[0].hypot(dv[1]).max(1e-10)).min(1.);
                let target_turn = (4.0 * turn).clamp(-2.5, 2.5);
                c = [previous[0]+slew*dv[0], previous[1]+slew*dv[1], previous[2]+(target_turn-previous[2]).clamp(-4.*dt,4.*dt)];
                self.reef_velocity = c;
            }
            if self.scene.mode == Mode::TestDrive || self.cmd.field_relative {
                let (cy, sy) = (yaw.cos(), yaw.sin());
                c = [c[0] * cy + c[1] * sy, -c[0] * sy + c[1] * cy, c[2]];
            }
            let body = swerve::Body { yaw, vel: [lin[0], lin[1]], omega: ang[2], mass, iz: iz.max(0.1), com: [com[0], com[1]], origin: [pos[0], pos[1]] };
            // a brownout (or a tripped breaker) disables every output: the wheels roll free, they
            // don't brake the robot to a stop at full current
            let (pushes, isum) = if self.bus.brownout || self.bus.tripped { (Vec::new(), 0.0) } else { drv.step(body, c, &down, bus_v, dt) };
            supply += isum;
            static DEBUG_DRIVE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
            if *DEBUG_DRIVE.get_or_init(|| std::env::var("DEBUG_DRIVE").is_ok()) && (self.time * 1000.0) as i64 % 250 == 0 {
                let fx: f64 = pushes.iter().map(|p| p.force[0]).sum();
                eprintln!("t {:.3} vx {:.3} fx {:.1} mass {:.1} iz {:.2}", self.time, lin[0], fx, mass, iz);
            }
            for p in pushes {
                let at = pose.apply([p.at[0], p.at[1], 0.0]);
                self.engine.push(self.root_body, [p.force[0], p.force[1], 0.0], at);
            }
        }

        // ---- hooks on a CAGE or a RUNG ----
        self.climb();

        // ---- the engine ----
        self.engine.step();
        self.time += dt;
        self.bus.step(supply, dt);
        if !self.engine.finite() {
            let msg = "The simulation blew up (a value went to infinity). Try a smaller step or softer settings.";
            if !self.warnings.iter().any(|w| w == msg) { self.warnings.push(msg.into()); }
        }

        // ---- the game ----
        if self.game.is_some() { self.game_step(); }
        self.cmd.release.clear();
    }

    /// Concept pickups (D3): a free piece in a running pickup zone is acquired after its dwell time
    /// and parked; held pieces are drawn at their holders and weigh on them.
    fn concept(&mut self) -> bool {
        let mut relocated = false;
        let off = self.disabled();
        let release: Vec<Id> = if off { vec![] } else { self.cmd.release.clone() };
        for mi in 0..self.mechs.len() {
            if self.mechs[mi].full { continue; }
            let mid = self.mechs[mi].id;
            // let go
            if release.contains(&mid) {
                for hi in 0..self.mechs[mi].holders.len() { relocated |= self.let_go(mi, hi); }
            }
            self.mechs[mi].wait = (self.mechs[mi].wait - self.dt).max(0.0);
            // a flywheel up to speed shoots what it's been fed
            for hi in 0..self.mechs[mi].holders.len() {
                let h = &self.mechs[mi].holders[hi];
                if let Release::Launch { shaft, .. } = h.release && h.settled().is_some() && self.up_to_speed(shaft) { relocated |= self.let_go(mi, hi); }
            }
            while self.hand_on(mi) { relocated = true; }
            // pick up
            let Some((link, zpose, size, drive, filter, acquire)) = self.mechs[mi].pickup.clone() else { continue };
            let running = drive.is_none_or(|d| !off && self.cmd.run.get(&d).is_some_and(|v| *v > 0.0));
            // as many at once as it has places for, those it's already drawing in first
            let mut room = if running { self.mechs[mi].holders.iter().filter(|h| h.piece.is_none()).count() } else { 0 };
            let zp = self.link_pose(link).mul(&zpose);
            let inv = zp.inverse();
            let mut inside: Vec<(usize, Pose)> = vec![];
            if room > 0 {
                for (pi, p) in self.pieces.iter().enumerate() {
                    if p.at != PieceWhere::Free || self.time < p.loose_until { continue; }
                    let k = &self.kinds[p.kind];
                    if !filter.is_empty() && !filter.contains(&k.id) { continue; }
                    let (pos, quat) = self.engine.free_pose(p.jnt);
                    let l = inv.apply(pos);
                    if (0..3).all(|i| l[i].abs() <= size[i] / 2.0 + 0.4 * k.bound().min(0.1)) { inside.push((pi, Pose::new(pos, quat))); }
                }
            }
            let begun = |m: &MechRt, pi: usize| m.dwell.get(&pi).copied().unwrap_or(0.0);
            inside.sort_by(|a, b| begun(&self.mechs[mi], b.0).total_cmp(&begun(&self.mechs[mi], a.0)));
            let mut seen = vec![];
            for (pi, at) in inside {
                if room == 0 { break; }
                room -= 1;
                seen.push(pi);
                // the rollers have it: it moves with the mechanism while it's drawn in (a piece
                // dropped through a funnel doesn't fall out the bottom)
                let (mut lv, _) = self.engine.velocity_at(self.links[link].body, at.pos);
                // and rollers pull it in as the robot drives on, out of the next one's way
                if drive.is_some() && let Some(to) = self.mechs[mi].holders.iter().filter(|h| h.piece.is_none())
                    .map(|h| sub(self.link_pose(h.link).mul(&h.pose).pos, at.pos)).min_by(|a, b| len(*a).total_cmp(&len(*b))) {
                    lv = add(lv, scale(norm(to), DRAW_SPEED.min(len(to) / self.dt)));
                }
                self.engine.set_free(self.pieces[pi].jnt, at.pos, at.quat, lv, [0.0; 3]);
                let t = self.mechs[mi].dwell.entry(pi).or_insert(0.0);
                *t += self.dt;
                if *t < acquire { continue; }
                // a store fills from its first place, an intake takes each piece in its own lane
                let first = self.mechs[mi].flows;
                let lane = |h: &HolderRt| if first { 0.0 } else { len(sub(self.link_pose(h.link).mul(&h.pose).pos, at.pos)) };
                let Some(h) = self.mechs[mi].holders.iter().enumerate().filter(|(_, h)| h.piece.is_none()).min_by(|a, b| lane(a.1).total_cmp(&lane(b.1))).map(|x| x.0) else { break };
                let from = Some((self.link_pose(0).inverse().mul(&at), 0.0, SETTLE_IN));
                self.mechs[mi].holders[h].piece = Some(pi);
                self.mechs[mi].holders[h].from = from;
                self.pieces[pi].at = PieceWhere::Held { mech: mid };
                relocated = true;
                let name = &self.kinds[self.pieces[pi].kind].name;
                if self.game.is_some() { self.matched.log.push(Event { time: self.matched.time, what: format!("picked up {name}"), points: 0.0, source: String::new() }); }
            }
            self.mechs[mi].dwell.retain(|k, _| seen.contains(k));
        }
        // held pieces: parked out of the way, drawn at the holder, weighing on it
        for mi in 0..self.mechs.len() {
            for hi in 0..self.mechs[mi].holders.len() {
                let h = self.mechs[mi].holders[hi].clone();
                let Some(pi) = h.piece else { continue };
                let mut hp = self.link_pose(h.link).mul(&h.pose);
                let k = &self.kinds[self.pieces[pi].kind];
                let (_, lay) = k.resting();
                let rest = qmul(hp.quat, lay);
                let mut quat = rest;
                if let Some((from, t, total)) = h.from {
                    let from = self.link_pose(0).mul(&from);
                    let f = (t / total).clamp(0.0, 1.0);
                    hp.pos = add(scale(from.pos, 1.0 - f), scale(hp.pos, f));
                    if f < 1.0 { quat = from.quat; }
                    self.mechs[mi].holders[hi].from = (t < total).then_some((h.from.unwrap().0, t + self.dt, total));
                }
                self.pieces[pi].shown = Pose::new(hp.pos, quat);
                let m = k.mass;
                self.engine.push(self.links[h.link].body, [0.0, 0.0, -m * G], hp.pos);
            }
        }
        // Put away pieces that are held, gone or parked: once, out of collision detection, so the
        // body falls asleep there and costs nothing (a feeder's store can hold dozens).
        for p in &mut self.pieces {
            if p.leaving.is_some_and(|t| self.time >= t) { p.leaving = None; if p.collides { self.engine.set_stored(p.body, false); } }
            let away = matches!(p.at, PieceWhere::Held { .. } | PieceWhere::Scored | PieceWhere::Parked);
            if away {
                let (pos, _) = self.engine.free_pose(p.jnt);
                if len(sub(pos, p.park)) > 0.05 { self.engine.set_free(p.jnt, p.park, self.kinds[p.kind].resting().1, [0.0; 3], [0.0; 3]); }
            }
            if p.collides == away {
                p.collides = !away;
                self.engine.set_stored(p.body, !p.collides);
            }
        }
        relocated
    }

    /// Lets go of what's in a holder: placed, or launched at the flywheel's speed, which pays for it.
    fn let_go(&mut self, mi: usize, hi: usize) -> bool {
        let Some(pi) = self.mechs[mi].holders[hi].piece.take() else { return false };
        self.mechs[mi].holders[hi].from = None;
        let h = self.mechs[mi].holders[hi].clone();
        let hp = self.link_pose(h.link).mul(&h.pose);
        let (_, lay) = self.kinds[self.pieces[pi].kind].resting();
        let mass = self.kinds[self.pieces[pi].kind].mass;
        let quat = qmul(hp.quat, lay);
        let (lv, _) = self.engine.velocity_at(self.links[h.link].body, hp.pos);
        let speed = match h.release {
            Release::Place { eject } => eject,
            Release::Launch { shaft, efficiency } => {
                let r = self.rollers.iter().find(|r| self.shafts[r.shaft].id == shaft).map_or(0.05, |r| r.radius);
                self.shafts.iter_mut().find(|s| s.id == shaft).map_or(0.0, |s| {
                    let speed = s.omega.abs() * r * efficiency;
                    // the energy came out of the wheel: the next shot waits for it to spin back up
                    let left = (s.omega * s.omega - mass * speed * speed / s.inertia.max(1e-7)).max(0.0).sqrt();
                    s.omega = left.copysign(s.omega);
                    s.omega_before = s.omega;
                    speed
                })
            }
        };
        let lin = add(lv, scale(hp.rotate([1.0, 0.0, 0.0]), speed));
        self.free_piece(pi, Pose::new(hp.pos, quat), lin);
        // the wheel has already given it its speed: it doesn't rub on the hood on its way out
        if matches!(h.release, Release::Launch { .. }) {
            self.pieces[pi].leaving = Some(self.time + 0.2);
            self.engine.pass_through(self.pieces[pi].body, BIT_ROBOT | crate::piece::BIT_PANEL);
        }
        self.seat_if_close(pi);
        true
    }

    /// Puts a held piece back in the world, moving at `lin`.
    fn free_piece(&mut self, pi: usize, at: Pose, lin: V3) {
        self.engine.set_free(self.pieces[pi].jnt, at.pos, at.quat, lin, [0.0; 3]);
        let p = &mut self.pieces[pi];
        p.at = PieceWhere::Free;
        p.collides = true;
        p.shown = at;
        p.loose_until = self.time + 0.5;
        p.leaving = None;
        self.engine.set_stored(self.pieces[pi].body, false);
    }

    /// Whether a flywheel is running and close to the speed it was asked for.
    fn up_to_speed(&self, shaft: Id) -> bool {
        let Some((si, s)) = self.shafts.iter().enumerate().find(|(_, s)| s.id == shaft) else { return false };
        self.drives.iter().any(|d| {
            let Target::Shaft { shaft } = d.target else { return false };
            let Some(v) = self.cmd.run.get(&d.id).filter(|v| shaft == si && **v > 0.0) else { return false };
            // what its motor can reach, if that's less than it was asked for
            let most = d.motor.free_speed() * self.bus.voltage / 12.0;
            let asked = if matches!(d.control, Control::Velocity { .. }) { v.min(0.9 * most) } else { 0.85 * most * v / 12.0 };
            s.omega.abs() >= UP_TO_SPEED * asked
        })
    }

    /// A hand-off (Concept): the first piece goes to the next mechanism, when there's room for it
    /// there and the drive that feeds it runs. (`concept` asks again until it says no: one with no wait
    /// between pieces hands on all it has.) Into a mechanism in Full it's dropped for real.
    fn hand_on(&mut self, mi: usize) -> bool {
        let Some(p) = self.mechs[mi].pass.clone() else { return false };
        if self.mechs[mi].wait > 0.0 || !p.drive.is_none_or(|d| self.cmd.run.get(&d).is_some_and(|v| *v > 0.0)) { return false; }
        let Some((hi, pi)) = self.mechs[mi].holders.iter().enumerate().find_map(|(i, h)| Some((i, h.settled()?))) else { return false };
        let to = &self.mechs[p.to];
        let kind = &self.kinds[self.pieces[pi].kind];
        if to.pickup.as_ref().is_some_and(|x| !x.4.is_empty() && !x.4.contains(&kind.id)) { return false; }
        let here = self.pieces[pi].shown;
        if to.full {
            let Some(drop) = to.pickup.as_ref().map(|x| self.link_pose(x.0).mul(&x.1).pos).or_else(|| to.holders.first().map(|h| self.link_pose(h.link).mul(&h.pose).pos)) else { return false };
            let clear = 1.6 * kind.bound();
            if self.pieces.iter().any(|x| x.at == PieceWhere::Free && len(sub(self.engine.free_pose(x.jnt).0, drop)) < clear) { return false; }
            let (lv, _) = self.engine.velocity_at(self.root_body, drop);
            self.free_piece(pi, Pose::new(drop, here.quat), lv);
        } else {
            let Some(slot) = to.holders.iter().position(|h| h.piece.is_none()) else { return false };
            let there = self.link_pose(to.holders[slot].link).mul(&to.holders[slot].pose).pos;
            let took = (len(sub(there, here.pos)) / HAND_SPEED).max(0.05);
            let from = self.link_pose(0).inverse().mul(&here);
            let to = &mut self.mechs[p.to];
            to.holders[slot].piece = Some(pi);
            to.holders[slot].from = Some((from, 0.0, took));
            self.pieces[pi].at = PieceWhere::Held { mech: to.id };
        }
        self.mechs[mi].holders[hi].piece = None;
        self.mechs[mi].wait = p.every;
        if self.mechs[mi].flows { self.move_up(mi); }
        true
    }

    /// The pieces in a store move up into the places that have come free ahead of them.
    fn move_up(&mut self, mi: usize) {
        let chassis = self.link_pose(0).inverse();
        let mut next = 0;
        for hi in 0..self.mechs[mi].holders.len() {
            let Some(pi) = self.mechs[mi].holders[hi].piece else { continue };
            if hi != next {
                let from = chassis.mul(&self.pieces[pi].shown);
                let h = &mut self.mechs[mi].holders;
                h[hi].piece = None;
                h[hi].from = None;
                h[next].piece = Some(pi);
                h[next].from = Some((from, 0.0, SETTLE_IN));
            }
            next += 1;
        }
    }

    /// Whether a store on the robot has room for one more of a kind of piece.
    fn has_room(&self, kind: &str) -> bool {
        self.mechs.iter().any(|m| !m.full && m.flows && m.holders.iter().any(|h| h.piece.is_none())
            && m.pickup.as_ref().is_some_and(|p| p.4.is_empty() || p.4.iter().any(|k| k == kind)))
    }

    /// Concept's scoring assist: a piece let go close enough to a seat is seated and counted.
    fn seat_if_close(&mut self, pi: usize) {
        let Some(g) = &self.game else { return };
        let kid = self.kinds[self.pieces[pi].kind].id.clone();
        let pos = self.pieces[pi].shown.pos;
        let mut best: Option<(usize, f64)> = None;
        for (zi, z) in g.zones.iter().enumerate() {
            let Some(seat) = &z.seat else { continue };
            if z.piece != kid || self.matched.filled.get(zi).copied().unwrap_or(0) >= z.capacity { continue; }
            let d = len(sub(seat.pos, pos));
            if d <= seat.tolerance && best.is_none_or(|(_, b)| d < b) { best = Some((zi, d)); }
        }
        if let Some((zi, _)) = best {
            let z = g.zones[zi].clone();
            let seat = z.seat.clone().unwrap();
            self.pieces[pi].at = PieceWhere::Scored;
            self.pieces[pi].shown = Pose::new(seat.pos, euler_to_quat(seat.euler_deg.map(f64::to_radians)));
            self.score_zone(zi);
        }
    }

    fn score_zone(&mut self, zi: usize) {
        let Some(g) = &self.game else { return };
        let z = &g.zones[zi];
        let (m, t) = (&mut self.matched, &g.timing);
        // what's on its way when AUTO ends still counts as AUTO's
        let auto = m.running && m.time < t.auto + t.grace.min(t.pause);
        m.filled[zi] += 1;
        if m.running && !z.counts(t, m.time, m.out_first(&z.alliance, g.own())) {
            if m.time < t.judged() {
                m.record.wasted += 1;
                m.log.push(Event { time: m.time, what: format!("{} isn't counting now: no points", z.name), points: 0.0, source: String::new() });
            }
            return;
        }
        let pts = if auto { z.auto_points } else { z.teleop_points };
        if auto { m.auto_piece_points += pts; }
        m.score += pts;
        m.log.push(Event { time: m.time, what: format!("scored {}", z.name), points: pts, source: z.plain_name() });
    }

    /// Between AUTO and TELEOP, and after a match, robots are off.
    pub fn disabled(&self) -> bool {
        let m = &self.matched;
        self.game.as_ref().is_some_and(|g| m.running && (m.time >= g.timing.ends() || (g.timing.auto..g.timing.teleop_starts()).contains(&m.time)))
    }

    /// A climber coming down onto something it can hold takes hold of it, and lets go once the
    /// robot is back on the carpet and it's going up again. While it holds, its tip stays put, so
    /// its motor has the robot's weight on it. The robot is kept level and facing the same way, as
    /// one leaning on the structure is.
    fn climb(&mut self) {
        let Some(g) = &self.game else { return };
        let (dt, weight) = (self.dt, self.engine.subtree_mass(self.root_body) * G);
        for i in 0..self.climbers.len() {
            let c = self.climbers[i].clone();
            let body = self.links[c.link].body;
            let tip = self.link_pose(c.link).apply(c.tip);
            let v = self.engine.velocity_at(body, tip).0;
            let rising = v[2] - self.engine.velocity_at(self.root_body, tip).0[2];
            let Some((at, yaw)) = c.holding else {
                let near = g.tasks.iter().any(|t| matches!(&t.does, Doing::Climb { at, reach, grab, .. }
                    if at.iter().any(|a| (0..2).all(|k| (tip[k] - a[k]).abs() <= reach[k])) && grab.iter().any(|h| (h[0]..=h[1]).contains(&tip[2]))));
                if near && rising < -0.03 { self.climbers[i].holding = Some((tip, quat_to_euler(self.chassis_pose().quat)[2])); }
                continue;
            };
            // a stiff bar: 2 cm of give under the robot's weight. It can only hold the hook up.
            let k = weight / 0.02;
            let damp = 0.4 * k * dt.max(0.001).sqrt() * 0.05f64.sqrt();
            let up = k * (at[2] - tip[2]) - damp * v[2];
            if up <= 0.0 {
                if rising > 0.03 { self.climbers[i].holding = None; }
                continue;
            }
            let share = (up / weight).min(1.0);
            let side = |k2: usize| (k * (at[k2] - tip[k2]) - damp * v[k2]) * share;
            self.engine.push(body, [side(0), side(1), up], tip);
            let q = self.chassis_pose().quat;
            let e = qmul(axis_angle([0.0, 0.0, 1.0], yaw), qconj(q));
            let spin = self.engine.velocity_at(self.root_body, tip).1;
            let inertia = weight / G * 0.1;
            self.engine.torque(self.root_body, [0, 1, 2].map(|k| share * inertia * (625.0 * 2.0 * e[0].signum() * e[k + 1] - 50.0 * spin[k])));
        }
    }

    /// Whether the robot is doing one of the game's tasks now.
    fn doing(&self, d: &Doing) -> bool {
        let pose = self.chassis_pose();
        let over = |center: &[f64; 2], size: &[f64; 2]| {
            let fr = &self.project.robot.frame;
            let half = [fr.length / 2.0 + fr.bumper_thickness, fr.width / 2.0 + fr.bumper_thickness];
            let yaw = quat_to_euler(pose.quat)[2];
            let (d, u) = ([pose.pos[0] - center[0], pose.pos[1] - center[1]], [yaw.cos().abs(), yaw.sin().abs()]);
            let (c, s) = (yaw.cos(), yaw.sin());
            // two rectangles are apart if they are along any of their four directions
            d[0].abs() < size[0] / 2.0 + half[0] * u[0] + half[1] * u[1] && d[1].abs() < size[1] / 2.0 + half[0] * u[1] + half[1] * u[0]
                && (d[0] * c + d[1] * s).abs() < half[0] + size[0] / 2.0 * u[0] + size[1] / 2.0 * u[1]
                && (d[1] * c - d[0] * s).abs() < half[1] + size[0] / 2.0 * u[1] + size[1] / 2.0 * u[0]
        };
        match d {
            Doing::Leave { center, size } => !over(center, size),
            Doing::Park { center, size } => over(center, size),
            Doing::Climb { at, reach, grab, rise } => pose.pos[2] >= *rise && self.climbers.iter().any(|c| c.holding.is_some_and(|(p, _)| {
                at.iter().any(|a| (0..2).all(|k| (p[k] - a[k]).abs() <= reach[k])) && grab.iter().any(|h| (h[0]..=h[1]).contains(&p[2]))
            })),
        }
    }

    /// The tasks the robot is doing now, by name (for the screen).
    pub fn tasks_now(&self) -> Vec<String> {
        let Some(g) = &self.game else { return vec![] };
        g.tasks.iter().filter(|t| t.alliance == g.own() && self.doing(&t.does)).map(|t| plain(&t.name)).collect()
    }

    /// Counts the tasks done when AUTO ends, or when the match is judged: the best of each group.
    fn judge(&mut self, auto: bool) {
        let g = self.game.clone().unwrap();
        let mut got: Vec<(String, String, f64)> = vec![];
        for t in g.tasks.iter().filter(|t| t.alliance == g.own()) {
            let pts = if auto { t.auto_points } else { t.points };
            if pts <= 0.0 || !self.doing(&t.does) { continue; }
            let name = plain(&t.name);
            let group = if t.group.is_empty() { name.clone() } else { t.group.clone() };
            match got.iter_mut().find(|x| x.0 == group) {
                Some(x) => if pts > x.2 { (x.1, x.2) = (name, pts); },
                None => got.push((group, name, pts)),
            }
        }
        for (_, name, points) in got {
            self.matched.score += points;
            self.matched.log.push(Event { time: self.matched.time, what: name.clone(), points, source: name.clone() });
            self.matched.tasks.push((name, points));
        }
    }

    /// Notes what the match card shows besides the log: time wasted, the battery, rules broken.
    fn keep_record(&mut self, g: &GamePack) {
        let (dt, t) = (self.dt, self.matched.time);
        let r = &mut self.matched.record;
        r.energy += self.bus.voltage * self.bus.current * dt;
        if r.lowest_voltage == 0.0 || self.bus.voltage < r.lowest_voltage { r.lowest_voltage = self.bus.voltage; }
        if self.bus.brownout { r.brownout += dt; }
        // the rest moves slowly enough to look at ten times a second
        const EVERY: f64 = 0.1;
        if (t / EVERY).floor() == ((t - dt) / EVERY).floor() || self.disabled() { return; }
        let mut held: HashMap<&str, u32> = HashMap::new();
        for p in self.pieces.iter().filter(|p| matches!(p.at, PieceWhere::Held { .. })) { *held.entry(&self.kinds[p.kind].id).or_default() += 1; }
        let robot = self.chassis_pose();
        let (v, _) = self.engine.velocity_at(self.root_body, robot.pos);
        let waiting = v[0].hypot(v[1]) < 0.3 && g.feeders.iter().any(|f| (f.pos[0] - robot.pos[0]).hypot(f.pos[1] - robot.pos[1]) <= f.reach
            && (!held.contains_key(f.piece.as_str()) || self.has_room(&f.piece)));
        let mut broken: Vec<String> = g.limits.iter().filter(|l| held.get(l.piece.as_str()).is_some_and(|n| *n > l.held))
            .map(|l| format!("held more than {} {}", l.held, self.kinds.iter().find(|k| k.id == l.piece).map_or(l.piece.as_str(), |k| k.name.as_str()))).collect();
        if let Some(size) = &g.robot_size {
            let inv = robot.inverse();
            let poses = self.links.iter().enumerate().map(|(i, l)| (l.id, inv.mul(&self.link_pose(i)).mul(&Pose::at(neg(l.origin))))).collect();
            let m = crate::size::Measurements::measure(&self.project.robot, &self.lib, &poses);
            let l = crate::size::Limits::for_pose(size, false);
            const SLOP: f64 = 0.003;
            if m.reach.metres > l.extension + SLOP { broken.push("over the extension limit".into()); }
            if l.height.is_some_and(|h| m.height() > h + SLOP) { broken.push("over the height limit".into()); }
            if l.one_side && m.sides.iter().filter(|s| s.metres > SLOP).count() > 1 { broken.push("extended past more than one side at once".into()); }
        }
        let empty = held.is_empty();
        let r = &mut self.matched.record;
        if waiting { r.waiting += EVERY; }
        if empty { r.empty += EVERY; }
        for b in broken { r.breaks(b, EVERY, t); }
    }

    fn game_step(&mut self) {
        let dt = self.dt;
        let before = self.matched.time;
        self.matched.time += dt;
        let g = self.game.clone().unwrap();
        if self.matched.running {
            let passed = |t: f64| before < t && self.matched.time >= t;
            let (auto, end) = (passed(g.timing.auto), passed(g.timing.judged()));
            if before < g.timing.ends() { self.keep_record(&g); }
            if auto { self.judge(true); }
            if end { self.judge(false); self.card = Some(Card::of(&self.matched, &g)); }
        }
        // pieces at rest in a zone without a seat (the trough, the PROCESSOR, the NET) count once
        for pi in 0..self.pieces.len() {
            if self.pieces[pi].at != PieceWhere::Free || self.pieces[pi].counted_on_field { continue; }
            let (pos, _) = self.engine.free_pose(self.pieces[pi].jnt);
            let kid = self.kinds[self.pieces[pi].kind].id.clone();
            for (zi, z) in g.zones.iter().enumerate() {
                if z.seat.is_some() || z.support.is_some() || z.piece != kid || self.matched.filled[zi] >= z.capacity { continue; }
                if z.contains(pos) {
                    self.score_zone(zi);
                    if let Some(e) = &z.exit {
                        // a goal that gives pieces back: out it goes, free again
                        let q = self.engine.free_pose(self.pieces[pi].jnt).1;
                        self.engine.set_free(self.pieces[pi].jnt, e.pos, q, scale(norm(e.dir), e.speed), [0.0; 3]);
                    } else {
                        self.pieces[pi].at = PieceWhere::Scored;
                        self.pieces[pi].shown = Pose::new(pos, self.engine.free_pose(self.pieces[pi].jnt).1);
                    }
                    break;
                }
            }
        }
        // a piece that comes to rest on a branch (Full: nobody seats it) is scored where it lies
        let mut still = vec![];
        for pi in 0..self.pieces.len() {
            if self.pieces[pi].at != PieceWhere::Free || self.pieces[pi].counted_on_field { continue; }
            let (pos, quat) = self.engine.free_pose(self.pieces[pi].jnt);
            let (lin, ang) = self.engine.velocity_at(self.pieces[pi].body, pos);
            if len(lin) > 0.15 || len(ang) > 1.0 { continue; }
            let kid = &self.kinds[self.pieces[pi].kind].id;
            let near = g.zones.iter().enumerate().find(|(zi, z)| z.piece == *kid && self.matched.filled[*zi] < z.capacity
                && (z.support.is_some() && z.contains(pos) || z.seat.as_ref().is_some_and(|s| len(sub(s.pos, pos)) < SETTLE_REACH
                    && match self.kinds[self.pieces[pi].kind].shape {
                        crate::piece::Shape::Tube { r_in, half, .. } => s.threaded(Pose::new(pos, quat), r_in, half),
                        _ => true,
                    })));
            let Some((zi, zone)) = near else { continue };
            // Sleeping bodies can drop their solver contacts. Once support has been
            // established, continue the dwell while the same peg is still through the bore.
            if zone.support.is_some() || zone.seat.as_ref().is_some_and(|s| s.peg_tip.is_some()) {
                if self.roller_load[pi] > 0.1 { continue; }
                let contacts = self.engine.contacts_of(self.pieces[pi].body);
                if contacts.iter().any(|(_, body, _, f)| *f > 0.1 && self.robot_bodies.contains(body)) { continue; }
                if !self.settle.get(&pi).is_some_and(|(z, _)| *z == zi) && !contacts.iter().any(|(name, _, _, force)| {
                    *force > 0. && name.strip_prefix('s').and_then(|i| i.parse::<usize>().ok())
                        .and_then(|i| g.statics.get(i)).is_some_and(|s| zone.support.as_ref().map_or(s.bore, |name| name == &s.name))
                }) { continue; }
            }
            still.push(pi);
            let entry = self.settle.entry(pi).or_insert((zi, 0.));
            if entry.0 != zi { *entry = (zi, 0.); }
            entry.1 += dt;
            if entry.1 >= SETTLE_TIME {
                self.pieces[pi].counted_on_field = true;
                self.score_zone(zi);
            }
        }
        self.settle.retain(|k, _| still.contains(k));
        // Feeders hand a piece to a robot standing by them, as a HUMAN PLAYER would: once it has
        // stopped there, not while it already holds one of that kind (unless it has a hopper with room), and not while the last one is
        // still on its way (falling or tumbling; one that ends up on the carpet is the robot's
        // loss), each from its own stock.
        if let Some(root) = self.root_joint.filter(|_| self.scene.game_pieces) {
            let (rp, _) = self.engine.free_pose(root);
            let (rv, _) = self.engine.velocity_at(self.root_body, rp);
            let stopped = rv[0].hypot(rv[1]) < 0.3 && !self.disabled();
            for (fi, fd) in g.feeders.iter().enumerate() {
                if !stopped || self.feeders[fi].left == 0 || self.time - self.feeders[fi].last < fd.interval { continue; }
                if self.pieces.iter().any(|p| matches!(p.at, PieceWhere::Held { .. }) && self.kinds[p.kind].id == fd.piece) && !self.has_room(&fd.piece) { continue; }
                if len(sub([fd.pos[0], fd.pos[1], 0.0], [rp[0], rp[1], 0.0])) > fd.reach { continue; }
                let on_its_way = self.feeders[fi].piece.is_some_and(|pi| {
                    let p = &self.pieces[pi];
                    let (pp, _) = self.engine.free_pose(p.jnt);
                    p.at == PieceWhere::Free && self.time - self.feeders[fi].last < 4.0 && len(self.engine.velocity_at(p.body, pp).0) > 0.2
                });
                if on_its_way { continue; }
                let Some(pi) = self.pieces.iter().position(|p| p.at == PieceWhere::Parked && self.kinds[p.kind].id == fd.piece) else { continue };
                let k = &self.kinds[self.pieces[pi].kind];
                let (_, lay) = k.resting();
                let yaw = fd.dir[1].atan2(fd.dir[0]) + std::f64::consts::FRAC_PI_2;
                let quat = qmul(axis_angle([0.0, 0.0, 1.0], yaw), lay);
                self.engine.set_free(self.pieces[pi].jnt, fd.pos, quat, scale(norm(fd.dir), fd.speed), [0.0; 3]);
                self.pieces[pi].at = PieceWhere::Free;
                self.pieces[pi].collides = true;
                self.engine.set_stored(self.pieces[pi].body, false);
                self.feeders[fi].last = self.time;
                self.feeders[fi].left -= 1;
                self.feeders[fi].piece = Some(pi);
            }
        }
        // scored pieces that were seated stay; free pieces that leave the field come back to a feeder
        let (hx, hy) = (g.field.length / 2.0 + 0.5, g.field.width / 2.0 + 0.5);
        for p in &mut self.pieces {
            if p.at != PieceWhere::Free { continue; }
            let (pos, _) = self.engine.free_pose(p.jnt);
            if pos[0].abs() > hx || pos[1].abs() > hy || pos[2] < -1.0 { p.at = PieceWhere::Parked; }
        }
    }

    /// Starts a timed match from now.
    pub fn start_match(&mut self) {
        let n = self.matched.filled.len();
        self.matched = Match { running: true, filled: vec![0; n], ..Default::default() };
        self.card = None;
    }

    /// Back to practice with no clock, from where the robot is.
    pub fn end_match(&mut self) {
        self.matched.running = false;
        self.card = None;
    }

    /// The robot's centre of mass and how far it is inside the wheels' footprint.
    fn tipping(&self) -> (V3, Vec<[f64; 2]>, f64) {
        let com = self.engine.subtree_com(self.root_body);
        let Some(d) = &self.drive else { return (com, vec![], 1.0) };
        let lp = self.link_pose(0);
        let pts: Vec<[f64; 2]> = d.pts.iter().map(|p| { let w = lp.apply([p[0], p[1], 0.0]); [w[0], w[1]] }).collect();
        // convex footprint of the wheels (four corners, in order round the robot)
        let mut ord = pts.clone();
        let cx = ord.iter().map(|p| p[0]).sum::<f64>() / ord.len() as f64;
        let cy = ord.iter().map(|p| p[1]).sum::<f64>() / ord.len() as f64;
        ord.sort_by(|a, b| (a[1] - cy).atan2(a[0] - cx).partial_cmp(&(b[1] - cy).atan2(b[0] - cx)).unwrap());
        let mut margin = f64::INFINITY;
        for i in 0..ord.len() {
            let (a, b) = (ord[i], ord[(i + 1) % ord.len()]);
            let e = [b[0] - a[0], b[1] - a[1]];
            let n = [e[1], -e[0]];
            let l = (n[0] * n[0] + n[1] * n[1]).sqrt().max(1e-9);
            // inside is to the left of each edge going round counter-clockwise
            let d = -((com[0] - a[0]) * n[0] + (com[1] - a[1]) * n[1]) / l;
            margin = margin.min(d);
        }
        (com, ord, margin)
    }

    /// MuJoCo's rigid contacts on piece `i` (for finding what holds a piece up)
    pub fn piece_contacts(&self, i: usize) -> Vec<(String, f64, f64)> {
        self.pieces.get(i).map_or(vec![], |p| self.engine.contacts_of(p.body).into_iter().map(|(n, _, d, f)| (n, d, f)).collect())
    }

    /// a sensor's reading by name
    pub fn sensor(&self, name: &str) -> Option<bool> { self.sensors.iter().find(|x| x.name == name).map(|x| x.on) }

    /// Reads every sensor: a beam break is broken while any piece (free or held) crosses its beam;
    /// a limit switch is on within its band. Then stops the runs waiting on one.
    fn read_sensors(&mut self) {
        for i in 0..self.sensors.len() {
            let on = match self.sensors[i].kind.clone() {
                SensorKind::Limit { jnt, at, band } => (self.engine.q(jnt) - at).abs() <= band,
                SensorKind::Beam { link, from, to } => {
                    let lp = self.link_pose(link);
                    let (a, b) = (lp.apply(from), lp.apply(to));
                    self.pieces.iter().any(|p| {
                        let pose = match p.at { PieceWhere::Free => { let (x, q) = self.engine.free_pose(p.jnt); Pose::new(x, q) }, PieceWhere::Held { .. } => p.shown, _ => return false };
                        let k = &self.kinds[p.kind];
                        if let crate::piece::Shape::Tube { r, r_in, half } = k.shape {
                            let local = pose.inverse();
                            return k.tube_overlap(local.apply(a), local.apply(b), r, r_in, half) > 0.;
                        }
                        let n = (len(sub(b, a)) / 0.005).ceil().clamp(2.0, 400.0) as usize;
                        (0..=n).any(|s| {
                            let pt = lerp(a, b, s as f64 / n as f64);
                            if len(sub(pt, pose.pos)) > k.bound() { return false; }
                            k.sdf_local(pose.inverse().apply(pt)) < 0.0
                        })
                    })
                }
            };
            self.sensors[i].on = on;
        }
        let stop: Vec<Id> = self.cmd.until.iter().filter(|(_, s)| self.sensor(s) == Some(true)).map(|(d, _)| *d).collect();
        for d in stop { self.cmd.run.remove(&d); self.cmd.until.remove(&d); }
    }

    pub fn snapshot(&self) -> Snapshot {
        let links = self.links.iter().enumerate().map(|(i, l)| LinkSnap { id: l.id, pose: self.link_pose(i) }).collect();
        let pieces = self.pieces.iter().enumerate().filter(|(_, p)| p.at != PieceWhere::Parked).map(|(index, p)| {
            let pose = match p.at {
                PieceWhere::Free => { let (pos, q) = self.engine.free_pose(p.jnt); Pose::new(pos, q) }
                _ => p.shown,
            };
            PieceSnap { index, kind: self.kinds[p.kind].id.clone(), pose, held: matches!(p.at, PieceWhere::Held { .. }), scored: p.at == PieceWhere::Scored || p.counted_on_field }
        }).filter(|p| p.pose.pos[2] > -5.0).collect();
        let rollers = self.rollers.iter().map(|r| {
            let lp = self.link_pose(r.link);
            let s = &self.shafts[r.shaft];
            RollerSnap { zero: lp.rotate(qrot(quat_from_to([0.,1.,0.], r.axis), [1.,0.,0.])), id: r.id, center: lp.apply(r.center), axis: lp.rotate(r.axis), angle: s.angle * r.ratio, speed: s.omega * r.ratio }
        }).collect();
        let drives = self.drives.iter().map(|d| {
            let (position, speed, target) = match d.target {
                Target::Joint { joint, .. } => { let j = &self.joints[joint]; (self.engine.q(j.jnt), self.engine.qd(j.jnt), self.cmd.targets.get(&d.id).copied().unwrap_or(0.0)) }
                Target::Shaft { shaft } => (self.shafts[shaft].angle, self.shafts[shaft].omega, self.cmd.run.get(&d.id).copied().unwrap_or(0.0)),
            };
            DriveSnap { id: d.id, volts: d.out.volts, current: d.out.current, supply: d.out.supply, position, speed, target, limited: d.out.limited }
        }).collect();
        let contacts = self.contacts.iter().zip(&self.contact_bodies).map(|(c, &(roller, piece))| ContactSnap { piece, tread_share: c.wheel_depth / c.depth.max(1e-12), point: c.point, normal: c.normal, force: c.normal_force, sliding: c.sliding, roller }).collect();
        let (com, support, tip_margin) = self.tipping();
        let speed = self.root_joint.map_or(0.0, |j| { let (l, _) = self.engine.free_vel(j); (l[0] * l[0] + l[1] * l[1]).sqrt() });
        let phase = self.game.as_ref().map_or("Practice".to_string(), |g| self.matched.phase(&g.timing).to_string());
        let phase_left = self.game.as_ref().filter(|_| self.matched.running).map_or(0.0, |g| g.timing.at(self.matched.time).1);
        // goals that only count some of the time: are ours counting now
        let goals = self.game.as_ref().filter(|_| self.matched.running).map_or(vec![], |g| {
            let mut out: Vec<(String, bool)> = vec![];
            for z in g.zones.iter().filter(|z| z.active.is_some() && z.alliance == g.own()) {
                let on = z.active.as_ref().is_some_and(|_| z.counts(&crate::game::Timing { grace: 0.0, ..g.timing.clone() }, self.matched.time, self.matched.out_first(&z.alliance, g.own())));
                if !out.iter().any(|o| o.0 == z.plain_name()) { out.push((z.plain_name(), on)); }
            }
            out
        });
        Snapshot {
            time: self.time, links, pieces, rollers, drives, contacts, bus_voltage: self.bus.voltage, bus_current: self.bus.current,
            energy: self.bus.energy, brownout: self.bus.brownout, breaker_heat: self.bus.breaker_heat, com, support, tip_margin, speed,
            score: self.matched.score, match_time: self.matched.time, phase, phase_left, goals, tasks: self.tasks_now(),
            active_position: self.active_position,
            reef_alignment: self.reef_target.map(|t| {
                let pose = self.chassis_pose();
                let [dx,dy,turn] = t.error(&self.project.robot,self.active_position,pose.pos,quat_to_euler(pose.quat)[2]);
                AlignmentSnap { right: t.right, distance: dx.hypot(dy), heading_error: turn }
            }),
            sensors: self.sensors.iter().map(|x| SensorSnap { name: x.name.clone(), on: x.on, beam: match x.kind {
                SensorKind::Beam { link, from, to } => { let lp = self.link_pose(link); Some([lp.apply(from), lp.apply(to)]) }
                _ => None,
            } }).collect(),
        }
    }

    /// A drive's name, for reports.
    pub fn drive_name(&self, id: Id) -> String { self.drives.iter().find(|d| d.id == id).map_or(String::new(), |d| d.name.clone()) }

    /// Gains from the model for a joint drive (D12's button), at the current pose.
    pub fn gains_from_model(&self, drive: Id) -> Option<Control> {
        let d = self.drives.iter().find(|d| d.id == drive)?;
        let Target::Joint { joint, .. } = d.target else { return None };
        let jr = &self.joints[joint];
        let mut bias = self.engine.bias(jr.jnt);
        for (fj, k) in &jr.followers { bias += self.engine.bias(*fj) * k; }
        let pl = control::Plant { kind: jr.kind, q: self.engine.q(jr.jnt), qd: 0.0, inertia: d.inertia, bias, range: jr.range, bus: 12.0 };
        Some(control::gains_from_model(&pl, &d.motor))
    }

    /// each Concept holder: its mechanism, where it is, and whether it holds a piece
    pub fn holders(&self) -> Vec<(Id, V3, bool)> {
        self.mechs.iter().flat_map(|m| m.holders.iter().map(move |h| (m.id, h, m.full))).filter(|x| !x.2)
            .map(|(id, h, _)| (id, self.link_pose(h.link).mul(&h.pose).pos, h.piece.is_some())).collect()
    }

    /// each Concept pickup zone: its mechanism, its pose in the world and its size
    pub fn pickup_zones(&self) -> Vec<(Id, Pose, V3)> {
        self.mechs.iter().filter(|m| !m.full).filter_map(|m| m.pickup.as_ref().map(|p| (m.id, self.link_pose(p.0).mul(&p.1), p.2))).collect()
    }

    /// the chassis's pose in the world
    pub fn chassis_pose(&self) -> Pose { self.link_pose(self.links.iter().position(|l| l.id == CHASSIS).unwrap_or(0)) }

    /// pieces in the world, free or held (for the Bench's report)
    pub fn piece_positions(&self) -> Vec<(V3, bool)> {
        self.pieces.iter().map(|p| {
            let held = matches!(p.at, PieceWhere::Held { .. });
            let pos = if p.at == PieceWhere::Free { self.engine.free_pose(p.jnt).0 } else { p.shown.pos };
            (pos, held)
        }).collect()
    }

    /// the robot-frame x of the rearmost and frontmost rollers in contact mode (Bench)
    pub fn roller_x_range(&self) -> Option<(f64, f64)> {
        let xs: Vec<f64> = self.rollers.iter().filter(|r| r.full).map(|r| self.links[r.link].origin[0] + r.center[0]).collect();
        if xs.is_empty() { None } else { Some((xs.iter().cloned().fold(f64::INFINITY, f64::min), xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max))) }
    }

    pub fn roller_speed(&self, shaft: Id) -> f64 { self.shafts.iter().find(|s| s.id == shaft).map_or(0.0, |s| s.omega) }

    /// stator current of these drives together, A
    pub fn snapshot_drive_currents(&self, ids: &[Id]) -> f64 { self.drives.iter().filter(|d| ids.contains(&d.id)).map(|d| d.out.current).sum() }
    /// the squeeze on pieces this step: the rollers' normal forces together, N
    pub fn contact_force(&self) -> f64 { self.contacts.iter().zip(&self.contact_bodies).filter(|(_, bodies)| bodies.0 != 0).map(|(c, _)| c.normal_force).sum() }
    /// (slices touching, slices slipping) this step
    pub fn contact_counts(&self) -> (usize, usize) { (self.contacts.len(), self.contacts.iter().filter(|c| c.sliding).count()) }
    /// a piece's turn about the vertical (its long axis's heading, for a tube)
    pub fn piece_yaw(&self, i: usize) -> f64 {
        let Some(p) = self.pieces.get(i) else { return 0.0 };
        let q = if p.at == PieceWhere::Free { self.engine.free_pose(p.jnt).1 } else { p.shown.quat };
        let ax = qrot(q, [0.0, 0.0, 1.0]);
        let yaw = ax[0].atan2(ax[1]);
        // a tube lying across the robot (along y) has no turn; either end forward is the same
        let y = yaw.rem_euclid(std::f64::consts::PI);
        if y > std::f64::consts::FRAC_PI_2 { y - std::f64::consts::PI } else { y }
    }
}
