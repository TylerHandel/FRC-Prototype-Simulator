//! What a game asks of a robot, whether yours does it, and ways to make it.
//!
//! A way is a whole robot, already built and already checked here: it starts inside the size limits,
//! it reaches, it has a button for it, and something hands it the pieces. A way that fails its own
//! check is never offered. `tests/jobs.rs` then plays each of them.
use crate::game::{Doing, GamePack, StaticShape, Zone, goal_kind};
use crate::size::{Limits, Measurements};
use library::{IN, Library, Piece, PieceLaw, PieceShape};
use model::math::*;
use model::templates::{self, Mount, Params, Rigging, Template};
use rayon::prelude::*;
use model::{Action, Binding, Button, DriveTarget, Holder, Id, Joint, MechKind, Mechanism, Pose, Preset, PresetTarget, Release, Robot};
use std::collections::HashMap;

const G: f64 = 9.80665;

/// Room kept inside a size limit, m.
const SPARE: f64 = 0.01;

// ---------------------------------------------------------------- the game's side

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Group { Get, Carry, Score, Robot }

impl Group {
    pub fn label(self) -> &'static str {
        match self { Group::Get => "Get pieces", Group::Carry => "Carry them", Group::Score => "Score them", Group::Robot => "The robot itself" }
    }
}

/// What a job needs done. A goal or a task is its place in the season's list.
#[derive(Debug, Clone, PartialEq)]
pub enum Need { Floor(String), Feeder(String), Carry(String), Goal(usize), Task(usize) }

#[derive(Debug, Clone)]
pub struct Job { pub need: Need, pub group: Group, pub title: String, pub worth: String }

/// A kind of goal, and where a robot has to let go of a piece for it.
#[derive(Debug, Clone)]
pub struct Goal {
    pub kind: String,
    pub piece: String,
    /// one of its zones, by its place in the pack
    pub zone: usize,
    /// where to let go, and the lowest and highest that still work
    pub at: V3,
    pub low: f64,
    pub high: f64,
    /// how far past the front bumper that is, with the robot up against whatever stops it
    pub past: f64,
    /// which way the robot faces there, rad
    pub heading: f64,
    /// the top of its opening, and how wide it is
    pub top: f64,
    pub across: f64,
    pub points: [f64; 2],
}

/// A game, read for what it asks of a robot.
#[derive(Debug, Clone)]
pub struct Season { pub pack: GamePack, pub goals: Vec<Goal>, pub jobs: Vec<Job> }

fn piece_name(lib: &Library, id: &str) -> String { lib.piece(id).map_or(id.into(), |p| p.name.clone()) }

/// "on L4", "in the HUB"
fn on_or_in(goal: &str) -> String {
    let level = goal.strip_prefix('L').is_some_and(|n| n.parse::<u32>().is_ok());
    if level { format!("on {goal}") } else { format!("in the {goal}") }
}

/// "3 in AUTO, 2 after"
fn worth(points: [f64; 2]) -> String {
    match points {
        [a, t] if a == t => format!("{t:.0} {}", if t == 1.0 { "point" } else { "points" }),
        [a, 0.0] => format!("{a:.0} in AUTO"),
        [0.0, t] => format!("{t:.0} at the end"),
        [a, t] => format!("{a:.0} in AUTO, {t:.0} after"),
    }
}

/// Something solid on the field, ready to be asked whether a point is in it.
#[derive(Clone, Copy)]
struct Solid<'a> { shape: &'a StaticShape, into: Pose, at: V3, reach: f64 }

impl Solid<'_> {
    fn all(g: &GamePack) -> Vec<Solid<'_>> {
        g.statics.iter().filter(|s| !s.ghost).map(|s| Solid { shape: &s.shape, into: Pose::new(s.pos, euler_to_quat(s.euler_deg.map(f64::to_radians))).inverse(), at: s.pos,
            reach: match s.shape { StaticShape::Box { size } => len(size) / 2.0, StaticShape::Cylinder { radius, length } => radius.hypot(length / 2.0) } }).collect()
    }
    fn has(&self, p: V3) -> bool {
        if (0..3).any(|i| (p[i] - self.at[i]).abs() > self.reach) { return false; }
        let l = self.into.apply(p);
        match self.shape {
            StaticShape::Box { size } => (0..3).all(|i| l[i].abs() <= size[i] / 2.0),
            StaticShape::Cylinder { radius, length } => l[0].hypot(l[1]) <= *radius && l[2].abs() <= length / 2.0,
        }
    }
}

impl Goal {
    fn new(g: &GamePack, zi: usize, kind: String, lib: &Library) -> Goal {
        let z: &Zone = &g.zones[zi];
        let small = lib.piece(&z.piece).map_or(0.1, |p| size(p).0);
        let at = z.seat.as_ref().map_or(z.center, |s| s.pos);
        // what's near it, and which of that could stop a bumper
        let solids: Vec<Solid> = Solid::all(g).into_iter().filter(|s| (s.at[0] - at[0]).hypot(s.at[1] - at[1]) < s.reach + 2.2).collect();
        let low_ones: Vec<Solid> = solids.iter().filter(|s| s.at[2] - s.reach < 0.15).copied().collect();
        // Drive at it from every side, bumpers first, and see how close each gets.
        let mut best = (f64::INFINITY, 0.0);
        for k in 0..24 {
            let yaw = std::f64::consts::PI * (k as f64 / 12.0);
            let (d, n) = ([yaw.cos(), yaw.sin()], [-yaw.sin(), yaw.cos()]);
            let blocked = |s: f64| (-4..=4).any(|j| [0.04, 0.09, 0.14].iter().any(|h| {
                let p = [at[0] - d[0] * s + n[0] * 0.1 * j as f64, at[1] - d[1] * s + n[1] * 0.1 * j as f64, *h];
                low_ones.iter().any(|x| x.has(p))
            }));
            let back = [at[0] - d[0] * 1.5, at[1] - d[1] * 1.5];
            if back[0].abs() > g.field.length / 2.0 || back[1].abs() > g.field.width / 2.0 { continue; }
            let mut s = 1.5;
            while s > 0.0 && !blocked(s - 0.01) { s -= 0.01; }
            // straight on, when it makes no difference
            if s < best.0 - 0.015 { best = (s.max(0.0), yaw); }
        }
        let (mut past, heading) = if best.0.is_finite() { best } else { (0.0, 0.0) };
        let d = [heading.cos(), heading.sin(), 0.0];
        let mut at = at;
        let (low, high);
        if let Some(s) = &z.seat {
            (low, high) = (at[2] - 0.4 * s.tolerance, at[2] + 0.5 * s.tolerance);
        } else {
            // how far its near side is from its middle, and how far down and up it goes
            let edge = |dir: V3| { let mut e = 0.0; while e < 3.0 && z.contains(add(z.center, scale(dir, e + 0.01))) { e += 0.01; } e };
            let (near, down, up) = (edge(scale(d, -1.0)), edge([0.0, 0.0, -1.0]), edge([0.0, 0.0, 1.0]));
            past = (past - near).max(0.0);
            // something in front of it at that height: over the top, then
            let wall = (-10..=12).any(|k| { let p = sub(z.center, scale(d, near + 0.01 * k as f64)); solids.iter().any(|s| s.has(p)) });
            if wall {
                past += small / 2.0 + 0.03;
                at[2] = z.center[2] + up + small / 2.0;
                (low, high) = (z.center[2] + up, at[2] + 0.4);
            } else if z.support.is_some() {
                // it has to come to rest on something: dropped in from the top half
                at[2] = z.center[2] + 0.6 * up;
                (low, high) = (z.center[2], z.center[2] + up);
            } else {
                (low, high) = (z.center[2] - down + 0.2 * small, z.center[2] + up);
            }
            at = [z.center[0] - d[0] * near, z.center[1] - d[1] * near, at[2]];
        }
        Goal { kind, piece: z.piece.clone(), zone: zi, at, low, high, past, heading, top: z.center[2] + z.size[2] / 2.0, across: z.size[0].min(z.size[1]), points: [z.auto_points, z.teleop_points] }
    }
}

impl Season {
    pub fn new(pack: &GamePack, lib: &Library) -> Season {
        let own = pack.own();
        let mut goals: Vec<Goal> = vec![];
        for (zi, z) in pack.zones.iter().enumerate().filter(|(_, z)| z.alliance == own) {
            // the same height and points as one already read: the same kind
            if goals.iter().any(|g| { let o = &pack.zones[g.zone]; o.piece == z.piece && [o.auto_points, o.teleop_points] == [z.auto_points, z.teleop_points] && (o.center[2] - z.center[2]).abs() < 0.05 }) { continue; }
            let kind = goal_kind(&pack.zones, &z.plain_name());
            goals.push(Goal::new(pack, zi, kind, lib));
        }
        let mut pieces: Vec<&str> = goals.iter().map(|g| g.piece.as_str()).chain(pack.feeders.iter().map(|f| f.piece.as_str())).chain(pack.pieces.iter().map(|p| p.piece.as_str())).collect();
        let mut seen = vec![];
        pieces.retain(|p| lib.piece(p).is_some() && !seen.contains(p) && { seen.push(*p); true });
        let mut jobs = vec![];
        for id in &pieces {
            let name = piece_name(lib, id);
            jobs.push(Job { need: Need::Floor(id.to_string()), group: Group::Get, title: format!("Pick {name} up off the carpet"), worth: String::new() });
            if pack.feeders.iter().any(|f| f.piece == *id && f.alliance == own) {
                jobs.push(Job { need: Need::Feeder(id.to_string()), group: Group::Get, title: format!("Take {name} from a human player"), worth: String::new() });
            }
        }
        for id in &pieces {
            let most = pack.limits.iter().find(|l| l.piece == *id).map(|l| l.held);
            if most.is_none_or(|n| n >= 4) {
                jobs.push(Job { need: Need::Carry(id.to_string()), group: Group::Carry, title: format!("Carry a lot of {}", piece_name(lib, id)), worth: most.map_or(String::new(), |n| format!("{n} at most")) });
            }
        }
        for (i, g) in goals.iter().enumerate() {
            jobs.push(Job { need: Need::Goal(i), group: Group::Score, title: format!("Score {} {}", piece_name(lib, &g.piece), on_or_in(&g.kind)), worth: worth(g.points) });
        }
        for (i, t) in pack.tasks.iter().enumerate().filter(|(_, t)| t.alliance == own) {
            jobs.push(Job { need: Need::Task(i), group: Group::Robot, title: t.name.clone(), worth: worth([t.auto_points, t.points]) });
        }
        Season { pack: pack.clone(), goals, jobs }
    }

    /// The most of a piece a robot may hold.
    pub fn most(&self, piece: &str) -> Option<u32> { self.pack.limits.iter().find(|l| l.piece == piece).map(|l| l.held) }
}

// ---------------------------------------------------------------- pieces

/// The way through rollers, and the longest way across, m.
pub fn size(p: &Piece) -> (f64, f64) {
    match p.shape {
        PieceShape::Sphere { d_in } => (d_in * IN, d_in * IN),
        PieceShape::Tube { outer_d_in, length_in, .. } => (outer_d_in * IN, length_in * IN),
        PieceShape::Cylinder { d_in, length_in } => (d_in.min(length_in) * IN, d_in.max(length_in) * IN),
        PieceShape::Box { x_in, y_in, z_in } => (x_in.min(y_in).min(z_in) * IN, x_in.max(y_in).max(z_in) * IN),
    }
}

fn wheel_radius(lib: &Library, wheel: &str) -> f64 { lib.wheel(wheel).map_or(0.0508, |w| w.radius()) }

/// Whether a mechanism is the right size for a piece; if not, why.
pub fn takes(m: &Mechanism, piece: &Piece, lib: &Library) -> Result<(), String> {
    let (small, long) = size(piece);
    let gap = |gap: f64, across: f64| {
        if gap > small { Err(format!("its rollers are {:.1} in. apart, too far to touch it", gap / IN)) }
        else if gap < 0.55 * small { Err(format!("it doesn't fit: the gap is {:.1} in.", gap / IN)) }
        else if across < long * 0.98 { Err(format!("it's too narrow, at {:.1} in.", across / IN)) }
        else { Ok(()) }
    };
    if let Some(p) = &m.pickup && !p.pieces.is_empty() && !p.pieces.contains(&piece.id) { return Err("it's set to take other pieces".into()); }
    match m.template.as_ref().map(|t| &t.params) {
        Some(Params::Intake { height, wheel, width, .. }) => gap(height - wheel_radius(lib, wheel), *width),
        Some(Params::Claw { gap: g, width, .. }) => gap(*g, *width),
        Some(Params::Shooter { gap: g, width, .. }) => gap(*g, *width),
        Some(Params::Indexer { gap: g, width, .. }) => gap(*g, *width),
        Some(Params::Hopper { length, width, height, .. }) if small > length.min(*width).min(*height) || long > length.max(*width) => Err("it's too small".into()),
        _ if m.pickup.is_none() && m.holders.is_empty() => Err("it doesn't hold pieces".into()),
        _ => Ok(()),
    }
}

// ---------------------------------------------------------------- where it can reach

/// Joint values, by joint.
pub type Values = HashMap<Id, f64>;

/// The joints between the chassis and a link, and the drives that move them.
struct Chain<'a> { joints: Vec<&'a Joint>, driven: Vec<(Id, Id, [f64; 2])>, start: Values }

impl<'a> Chain<'a> {
    fn new(r: &'a Robot, mut link: Id) -> Self {
        let mut joints = vec![];
        while let Some(j) = r.joint_of(link) {
            joints.push(j);
            link = j.parent;
            if joints.len() > r.joints.len() { break; }
        }
        joints.reverse();
        let mut driven = vec![];
        for j in &joints {
            let lead = j.follows.as_ref().map_or(j.id, |f| f.joint);
            if driven.iter().any(|(x, _, _)| *x == lead) { continue; }
            let Some(range) = r.joint(lead).and_then(|x| x.range) else { continue };
            if let Some(d) = r.drives.iter().find(|d| matches!(d.target, DriveTarget::Joint { joint, .. } if joint == lead)) { driven.push((lead, d.id, [range[0].min(range[1]), range[0].max(range[1])])); }
        }
        let mut start = r.start_values();
        for j in &r.joints { start.entry(j.id).or_insert(j.initial); }
        Chain { joints, driven, start }
    }

    fn pose(&self, v: &Values) -> Pose {
        self.joints.iter().fold(Pose::default(), |p, j| {
            let x = match &j.follows { Some(f) => v.get(&f.joint).map(|x| x * f.ratio), None => v.get(&j.id).copied() }.unwrap_or(j.initial);
            p.mul(&j.moved(j.range.map_or(x, |[a, b]| x.clamp(a.min(b), a.max(b)))))
        })
    }

    /// The joint values that make `cost` least: a look over the whole range, then closer in.
    fn solve(&self, cost: &dyn Fn(&Pose) -> f64) -> (Values, f64) {
        let n = match self.driven.len() { 0 => 1, 1 => 61, 2 => 25, 3 => 11, _ => 6 };
        let mut best = (self.start.clone(), cost(&self.pose(&self.start)));
        let total = (n as usize).pow(self.driven.len() as u32);
        let mut v = self.start.clone();
        for i in 0..total {
            let mut k = i;
            for (j, _, [lo, hi]) in &self.driven { v.insert(*j, lo + (hi - lo) * (k % n) as f64 / (n - 1).max(1) as f64); k /= n; }
            let c = cost(&self.pose(&v));
            if c < best.1 - 1e-12 { best = (v.clone(), c); }
        }
        let mut step: Vec<f64> = self.driven.iter().map(|(_, _, [lo, hi])| (hi - lo) / (n - 1).max(1) as f64).collect();
        for _ in 0..12 {
            for (i, (j, _, [lo, hi])) in self.driven.iter().enumerate() {
                for sign in [-1.0, 1.0] {
                    let mut v = best.0.clone();
                    let x = v.get(j).copied().unwrap_or(0.0);
                    v.insert(*j, (x + sign * step[i]).clamp(*lo, *hi));
                    let c = cost(&self.pose(&v));
                    if c < best.1 - 1e-12 { best = (v, c); }
                }
            }
            for s in &mut step { *s *= 0.6; }
        }
        best
    }
}

/// How far a point is outside [lo, hi].
fn off(x: f64, lo: f64, hi: f64) -> f64 { (lo - x).max(x - hi).max(0.0) }

/// Whether the robot is inside the game's size limits with its joints there; if not, by how much.
fn legal(r: &Robot, lib: &Library, g: &GamePack, v: &Values, start: bool) -> Result<(), String> {
    let m = Measurements::measure(r, lib, &r.poses_at(v));
    if m.below_floor.metres > 0.012 { return Err("it goes through the carpet".into()); }
    let Some(size) = &g.robot_size else { return Ok(()) };
    let l = Limits::for_pose(size, start);
    if l.fits(&m) { return Ok(()); }
    let when = if start { "to start" } else { "there" };
    if let Some(h) = l.height && m.height() > h { return Err(format!("it's {:.1} in. tall {when}, {:.1} over the limit", m.height() / IN, (m.height() - h) / IN)); }
    if m.reach.metres > l.extension { return Err(format!("it reaches {:.1} in. past its frame {when}, and {:.0} in. is the limit", m.reach.metres / IN, l.extension / IN)); }
    if l.one_side && m.extended() > 1 { return Err("it reaches out of two sides at once".into()); }
    Err(format!("its frame is {:.0} in. around, {:.0} at most", m.perimeter / IN, l.perimeter / IN))
}

fn front(r: &Robot) -> f64 { r.frame.length / 2.0 + r.frame.bumper_thickness }

/// Joint values that put a mechanism's holder where a goal wants the piece.
fn reaches(r: &Robot, lib: &Library, s: &Season, h: &Holder, goal: &Goal) -> Result<Values, String> {
    let c = Chain::new(r, h.link);
    let x = front(r) + goal.past;
    let small = lib.piece(&goal.piece).map_or(0.1, |p| size(p).0);
    let cost = |p: &Pose| {
        let at = p.mul(&h.pose);
        let dir = at.rotate([1.0, 0.0, 0.0]);
        // The height matters most, then being out far enough, then pointing at it. A little past it is
        // fine: the robot stands further back.
        10.0 * off(at.pos[2], goal.low, goal.high) + 10.0 * off(at.pos[0], x, 9.0) + (at.pos[2] - goal.at[2]).abs() + 0.2 * (at.pos[0] - x).max(0.0) + 0.3 * (0.98 - dir[0]).max(0.0) + 5.0 * (0.4 - dir[0]).max(0.0)
    };
    let (v, _) = c.solve(&cost);
    let at = c.pose(&v).mul(&h.pose);
    let (up, out) = (off(at.pos[2], goal.low, goal.high), off(at.pos[0], x, 9.0));
    if at.pos[2] < goal.low - 0.005 { return Err(format!("it stops {:.1} in. short of the {}", up / IN, goal.kind)); }
    if at.pos[2] > goal.high + 0.005 { return Err(format!("it can't get down to the {}", goal.kind)); }
    if out > (0.25 * small).min(0.03) { return Err(format!("it's {:.1} in. too far back from the {}", out / IN, goal.kind)); }
    if at.rotate([1.0, 0.0, 0.0])[0] < 0.35 { return Err(format!("it faces the wrong way at the {}", goal.kind)); }
    legal(r, lib, &s.pack, &v, false)?;
    Ok(v)
}

/// Joint values that put a mechanism's pickup zone on a piece at `z`, just off the front bumper.
fn picks(r: &Robot, lib: &Library, s: &Season, m: &Mechanism, piece: &Piece, z: [f64; 2]) -> Option<Values> {
    let p = m.pickup.as_ref()?;
    let c = Chain::new(r, p.link);
    let (small, _) = size(piece);
    let x = front(r) + small / 2.0;
    let zone = Pose::new(p.center, p.quat);
    let place = |l: &Pose| {
        let at = l.mul(&zone);
        let ball = [at.pos[0].max(x), at.pos[1], at.pos[2].clamp(z[0], z[1])];
        let d = at.inverse().apply(ball);
        ((0..3).map(|i| (d[i].abs() - p.size[i] / 2.0 - 0.02).max(0.0)).sum::<f64>(), len(sub(at.pos, ball)), at.rotate([1.0, 0.0, 0.0])[0])
    };
    let cost = |l: &Pose| { let (out, d, dir) = place(l); 10.0 * out + d + 0.3 * (0.4 - dir).max(0.0) };
    let (v, _) = c.solve(&cost);
    if place(&c.pose(&v)).0 > 0.004 { return None; }
    legal(r, lib, &s.pack, &v, false).ok()?;
    Some(v)
}

// ---------------------------------------------------------------- shooting

/// Where a shot comes down through height `up` above where it left, if it does: how far away, and
/// how steeply (down over along).
fn lands(speed: f64, angle: f64, up: f64) -> Option<(f64, f64)> {
    let (vx, vz) = (speed * angle.cos(), speed * angle.sin());
    let root = vz * vz - 2.0 * G * up;
    if root <= 0.0 || vx < 0.1 { return None; }
    let t = (vz + root.sqrt()) / G;
    Some((vx * t, (G * t - vz) / vx))
}

/// The speed that comes down through height `up`, `d` away.
fn speed_for(d: f64, angle: f64, up: f64) -> Option<f64> {
    let over = d * angle.tan() - up;
    (over > 0.0).then(|| (G * d * d / (2.0 * angle.cos().powi(2) * over)).sqrt())
}

/// A flywheel's shot at a goal: how far from the goal's middle to stand, m. A wheel shoots as soon as
/// it's nearly up to speed, so the slowest shot it lets go has to drop in from there too.
fn shot(goal: &Goal, small: f64, from_z: f64, speed: f64, angle: f64) -> Result<f64, String> {
    let short = || format!("its shot doesn't get up to the {}", goal.kind);
    let up = goal.top - from_z;
    let slow = lands(speed * crate::world::UP_TO_SPEED, angle, up).ok_or_else(short)?;
    let full = lands(speed, angle, up).ok_or_else(short)?;
    let d = (slow.0 + full.0) / 2.0;
    // over the near edge, with half the piece to spare
    let spread = (full.0 - slow.0) / 2.0;
    if (goal.across / 2.0 - spread) * slow.1 < 0.6 * small { return Err(format!("its shot comes in too flat for the {}", goal.kind)); }
    let near = goal.past + goal.across / 2.0 + 0.3;
    if d < near { return Err(format!("it would have to be closer to the {} than it can get", goal.kind)); }
    if d > 6.0 { return Err(format!("its shot goes past the {} from most of the field", goal.kind)); }
    Ok(d)
}

fn launcher(h: &Holder) -> Option<(Id, f64)> { match h.release { Release::Launch { shaft, efficiency } => Some((shaft, efficiency)), _ => None } }

fn flywheel(r: &Robot, shaft: Id) -> Option<(Id, f64, f64)> {
    let d = r.drives.iter().find(|d| matches!(d.target, DriveTarget::Shaft { shaft: s } if s == shaft))?;
    let radius = r.rollers.iter().find(|x| x.shaft == shaft)?;
    let run = r.controls.bindings.iter().find_map(|b| match b.action { Action::Run { drive, value, .. } if drive == d.id && value > 0.0 => Some(value), _ => None })?;
    Some((d.id, templates::wheel_radius(&radius.wheel), run))
}

fn shoots(r: &Robot, lib: &Library, h: &Holder, goal: &Goal) -> Result<(f64, f64), String> {
    let small = lib.piece(&goal.piece).map_or(0.1, |p| size(p).0);
    let Some((shaft, eff)) = launcher(h) else { return Err("it doesn't shoot".into()) };
    let (drive, radius, run) = flywheel(r, shaft).ok_or("its flywheel has no button")?;
    let d = r.drive(drive).ok_or("its flywheel has no motor")?;
    let free = lib.motor(&d.motor).map_or(600.0, |m| m.constants().free) / d.ratio;
    let turn = run.min(0.9 * free);
    let at = Chain::new(r, h.link);
    let pose = at.pose(&at.start).mul(&h.pose);
    let dir = pose.rotate([1.0, 0.0, 0.0]);
    let angle = dir[2].atan2(dir[0].hypot(dir[1]));
    Ok((shot(goal, small, pose.pos[2], turn * radius * eff, angle)?, turn))
}

// ---------------------------------------------------------------- does it?

/// Whether a robot does a job.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Answer {
    pub done: bool,
    /// the mechanism that does it, or comes closest
    pub by: Option<Id>,
    /// how it does it, or what's missing
    pub says: String,
    /// the position it does it in, when that's not how it starts
    pub position: Option<Id>,
    /// how far away it shoots from, m
    pub away: Option<f64>,
}

impl Answer {
    fn yes(by: Option<Id>, says: impl Into<String>) -> Self { Answer { done: true, by, says: says.into(), ..Default::default() } }
    fn no(by: Option<Id>, says: impl Into<String>) -> Self { Answer { done: false, by, says: says.into(), ..Default::default() } }
}

fn feet(m: f64) -> String {
    let inches = (m / IN).round() as i64;
    if inches % 12 == 0 { format!("{} ft", inches / 12) } else { format!("{} ft {} in.", inches / 12, inches % 12) }
}

/// The button that gets near these joint values: a position's, or none because it starts there.
fn position_for(r: &Robot, link: Id, name: &str, want: &dyn Fn(&Pose) -> bool) -> Option<Option<Id>> {
    let c = Chain::new(r, link);
    if want(&c.pose(&c.start)) { return Some(None); }
    // the one named for it, if there's one
    let mut presets: Vec<&Preset> = r.controls.presets.iter().collect();
    presets.sort_by_key(|p| p.name != name);
    presets.into_iter().filter(|p| r.controls.bindings.iter().any(|b| matches!(b.action, Action::Preset { preset } if preset == p.id))).find_map(|p| {
        let mut v = c.start.clone();
        v.extend(r.position_targets(p));
        want(&c.pose(&v)).then_some(Some(p.id))
    })
}

fn at_position(r: &Robot, m: &Mechanism, at: Option<Id>) -> String {
    match at.and_then(|at| r.controls.presets.iter().find(|p| p.id == at)) { Some(p) => format!("{}, at \"{}\"", m.name, p.name), None => m.name.clone() }
}

fn rest(piece: &Piece) -> f64 { size(piece).0 / 2.0 }

impl Season {
    /// The mechanisms that pick a piece up themselves, off the carpet or from a human player.
    fn gets(&self, r: &Robot, lib: &Library, m: &Mechanism, piece: &Piece) -> bool { self.floor(r, lib, m, piece).is_some() || self.fed(r, lib, m, piece).is_some() }

    /// Off the carpet: the joint values for it (none needed for an intake).
    fn floor(&self, r: &Robot, lib: &Library, m: &Mechanism, piece: &Piece) -> Option<Values> {
        takes(m, piece, lib).ok()?;
        match m.template.as_ref().map(|t| &t.params) {
            Some(Params::Intake { deploy, .. }) => {
                let mut v = r.start_values();
                if *deploy { for l in &m.links { if let Some(j) = r.joint_of(*l) && j.range.is_some() { v.insert(j.id, 0.0); } } }
                legal(r, lib, &self.pack, &v, false).ok()?;
                let t = m.template.as_ref()?;
                (t.mount.on.is_none() && t.mount.offset[2].abs() < 0.03).then_some(v)
            }
            Some(Params::Hopper { .. } | Params::Shooter { .. } | Params::Indexer { .. }) => None,
            _ => { let z = rest(piece); picks(r, lib, self, m, piece, [z, z]) }
        }
    }

    /// From a human player, who drops it from their station's height.
    fn fed(&self, r: &Robot, lib: &Library, m: &Mechanism, piece: &Piece) -> Option<Values> {
        takes(m, piece, lib).ok()?;
        let f = self.pack.feeders.iter().find(|f| f.piece == piece.id && f.alliance == self.pack.own())?;
        match m.template.as_ref().map(|t| &t.params) {
            Some(Params::Hopper { height, lid, .. }) => {
                let top = templates::geometry_pose(r, m.template.as_ref()?).apply([0.0, 0.0, *height])[2];
                (!lid && top + 0.08 < f.pos[2]).then(|| r.start_values())
            }
            Some(Params::Intake { .. } | Params::Shooter { .. } | Params::Indexer { .. }) => None,
            _ => picks(r, lib, self, m, piece, [0.35, f.pos[2] - 0.2]),
        }
    }

    /// Whether pieces get to a mechanism: it takes them itself, or another that does hands them on.
    fn supplied(&self, r: &Robot, lib: &Library, id: Id, piece: &Piece, depth: usize) -> bool {
        let Some(m) = r.mechanism(id) else { return false };
        if takes(m, piece, lib).is_err() { return false; }
        self.gets(r, lib, m, piece) || depth < r.mechanisms.len() && r.mechanisms.iter().any(|o| o.id != id && o.pass.as_ref().and_then(|p| p.to) == Some(id) && self.supplied(r, lib, o.id, piece, depth + 1))
    }

    /// Whether this robot does a job, and how; or what's missing.
    pub fn does(&self, r: &Robot, lib: &Library, need: &Need) -> Answer {
        let mut almost: Option<(u32, Answer)> = None;
        let mut miss = |rank: u32, a: Answer| if almost.as_ref().is_none_or(|(k, _)| rank > *k) { almost = Some((rank, a)); };
        match need {
            Need::Floor(id) | Need::Feeder(id) => {
                let Some(piece) = lib.piece(id) else { return Answer::default() };
                let floor = matches!(need, Need::Floor(_));
                for m in r.mechanisms.iter().filter(|m| m.pickup.is_some()) {
                    if let Err(why) = takes(m, piece, lib) { miss(0, Answer::no(Some(m.id), format!("{}: {why}.", m.name))); continue; }
                    let Some(v) = (if floor { self.floor(r, lib, m, piece) } else { self.fed(r, lib, m, piece) }) else { continue };
                    if matches!(m.template.as_ref().map(|t| &t.params), Some(Params::Intake { .. } | Params::Hopper { .. })) {
                        return Answer::yes(Some(m.id), if floor { m.name.clone() } else { format!("{}: they drop it in the top", m.name) });
                    }
                    let p = m.pickup.as_ref().unwrap();
                    let z = if floor { [rest(piece); 2] } else { [0.3, 0.75] };
                    let zone = Pose::new(p.center, p.quat);
                    let near = |l: &Pose| { let at = l.mul(&zone); let ball = [at.pos[0].max(front(r) + size(piece).0 / 2.0), at.pos[1], at.pos[2].clamp(z[0], z[1])]; let d = at.inverse().apply(ball); (0..3).all(|i| d[i].abs() <= p.size[i] / 2.0 + 0.03) };
                    match position_for(r, p.link, &if floor { format!("{} off the carpet", piece.name) } else { format!("Take {}", piece.name) }, &near) {
                        Some(at) => return Answer { position: at, ..Answer::yes(Some(m.id), at_position(r, m, at)) },
                        None => { let _ = v; miss(2, Answer::no(Some(m.id), format!("{} reaches it. It needs a button for it.", m.name))) }
                    }
                }
                // what falls on the carpet is an intake's to pick up
                if !floor { for m in &r.mechanisms { if self.floor(r, lib, m, piece).is_some() && matches!(m.kind, MechKind::Intake) { return Answer::yes(Some(m.id), format!("{} picks them up once they've dropped", m.name)); } } }
            }
            Need::Carry(id) => {
                let Some(piece) = lib.piece(id) else { return Answer::default() };
                let holds: Vec<(&Mechanism, usize)> = r.mechanisms.iter().filter(|m| takes(m, piece, lib).is_ok() && self.supplied(r, lib, m.id, piece, 0)).map(|m| (m, m.holders.len())).collect();
                let n: usize = holds.iter().map(|x| x.1).sum();
                let best = holds.iter().max_by_key(|x| x.1).map(|x| x.0.id);
                if n >= 8 { return Answer::yes(best, format!("about {n} at once")); }
                if n > 0 { return Answer::no(best, format!("It holds {n}.")); }
            }
            Need::Goal(i) => {
                let Some((goal, piece)) = self.goals.get(*i).and_then(|g| Some((g, lib.piece(&g.piece)?))) else { return Answer::default() };
                for m in &r.mechanisms {
                    for h in m.holders.iter().take(1) {
                        if let Err(why) = takes(m, piece, lib) { miss(0, Answer::no(Some(m.id), format!("{}: {why}.", m.name))); continue; }
                        let (mut position, mut away) = (None, None);
                        let how = if launcher(h).is_some() {
                            match shoots(r, lib, h, goal) {
                                Ok((d, turn)) => { away = Some(d); format!("{}, from {} away at {:.0} rpm", m.name, feet(d), turn / library::RPM) }
                                Err(why) => { miss(1, Answer::no(Some(m.id), format!("{}: {why}.", m.name))); continue; }
                            }
                        } else if matches!(m.kind, MechKind::Intake | MechKind::Hopper | MechKind::Indexer) {
                            continue;
                        } else {
                            if let Err(why) = reaches(r, lib, self, h, goal) { miss(1, Answer::no(Some(m.id), format!("{}: {why}.", m.name))); continue; }
                            let x = front(r) + goal.past;
                            let there = |l: &Pose| { let at = l.mul(&h.pose); off(at.pos[2], goal.low, goal.high) < 0.01 && off(at.pos[0], x, 9.0) < 0.031 && at.rotate([1.0, 0.0, 0.0])[0] > 0.34 };
                            match position_for(r, h.link, &format!("Score {}", goal.kind), &there) {
                                Some(at) => { position = at; at_position(r, m, at) }
                                None => { miss(3, Answer::no(Some(m.id), format!("{} reaches it. It needs a button for it.", m.name))); continue; }
                            }
                        };
                        if self.supplied(r, lib, m.id, piece, 0) { return Answer { position, away, ..Answer::yes(Some(m.id), how) }; }
                        miss(2, Answer::no(Some(m.id), format!("{} can, but nothing hands it {}.", m.name, piece.name)));
                    }
                }
            }
            Need::Task(i) => {
                let Some(t) = self.pack.tasks.get(*i) else { return Answer::default() };
                // only the best of a group counts
                if !t.group.is_empty() && let Some(b) = self.pack.tasks.iter().filter(|o| o.group == t.group && o.alliance == t.alliance && o.points > t.points).find(|o| {
                    let Doing::Climb { grab, rise, .. } = &o.does else { return false };
                    r.mechanisms.iter().any(|m| matches!(m.kind, MechKind::Hook | MechKind::Climber) && climbs(r, lib, &self.pack, m, grab, *rise).is_ok())
                }) && matches!(t.does, Doing::Climb { .. }) { return Answer::yes(None, format!("It does the {} instead, for more.", b.name)); }
                let Doing::Climb { grab, rise, .. } = &t.does else {
                    return if r.drivetrain.is_some() { Answer::yes(None, "Drive there") } else { Answer::no(None, "It has no drivetrain.") };
                };
                for m in r.mechanisms.iter().filter(|m| matches!(m.kind, MechKind::Hook | MechKind::Climber)) {
                    match climbs(r, lib, &self.pack, m, grab, *rise) {
                        Ok(up) => return Answer::yes(Some(m.id), format!("{} lifts it {:.0} in.", m.name, up / IN)),
                        Err(why) => miss(1, Answer::no(Some(m.id), format!("{}: {why}.", m.name))),
                    }
                }
            }
        }
        almost.map(|x| x.1).unwrap_or_default()
    }
}

/// How far a climber can pull the robot up from something at one of the `grab` heights.
fn climbs(r: &Robot, lib: &Library, g: &GamePack, m: &Mechanism, grab: &[[f64; 2]], rise: f64) -> Result<f64, String> {
    let (Some(link), Some(_)) = (m.links.last(), &m.template) else { return Err("the app can't tell what a climber from CAD holds on to".into()) };
    let tip = templates::tip(r, m);
    let c = Chain::new(r, *link);
    let Some((joint, drive, [lo, hi])) = c.driven.first().copied() else { return Err("nothing moves it".into()) };
    // the tip's height, from one end of its travel to the other
    let heights: Vec<(f64, f64)> = (0..=60).map(|i| { let v = lo + (hi - lo) * i as f64 / 60.0; let mut at = c.start.clone(); at.insert(joint, v); (v, c.pose(&at).apply(tip)[2]) }).collect();
    let (bottom, _) = heights.iter().fold((f64::INFINITY, 0.0), |b, (v, z)| if *z < b.0 { (*z, *v) } else { b });
    let (top, top_at) = heights.iter().fold((f64::NEG_INFINITY, 0.0), |b, (v, z)| if *z > b.0 { (*z, *v) } else { b });
    // it comes down onto the highest it can get above
    let Some(h) = grab.iter().filter(|b| top > b[0] + 0.02).map(|b| b[1].min(top)).reduce(f64::max) else {
        let lowest = grab.iter().map(|b| b[0]).reduce(f64::min).unwrap_or(0.0);
        return Err(format!("its hook has to get above {:.0} in., and stops at {:.0}", lowest / IN, top / IN));
    };
    let mut there = c.start.clone();
    there.insert(joint, top_at);
    legal(r, lib, g, &there, false)?;
    // two centimetres of give in the bar
    let up = h - bottom - 0.025;
    if up < rise { return Err(format!("it would lift the robot {:.0} in., and this takes {:.0}", up.max(0.0) / IN, rise / IN)); }
    let d = r.drive(drive).ok_or("it has no motor")?;
    let k = lib.motor(&d.motor).ok_or("it has no motor")?.constants();
    let torque = d.count as f64 * k.kt * d.stator_limit.min(k.stall_current) * d.ratio * d.efficiency;
    let force = match d.target { DriveTarget::Joint { spool_radius, .. } if spool_radius > 0.0 => torque / spool_radius,
        _ => torque / heights.windows(2).map(|w| ((w[1].1 - w[0].1) / (w[1].0 - w[0].0)).abs()).fold(1e-3, f64::max) };
    let weight = r.driven_mass() * G;
    if force < 1.2 * weight { return Err(format!("its motor pulls {:.0} lb at most, and the robot weighs {:.0}", force / library::LBF, weight / library::LBF)); }
    Ok(up)
}

// ---------------------------------------------------------------- the right size for a piece

/// A mechanism sized to a piece, and why it's that size.
#[derive(Debug, Clone)]
pub struct Fit { pub template: Template, pub why: Vec<String> }

/// How hard rollers should press on a piece, both sides together, m, and why.
fn squeeze(p: &Piece, claw: bool) -> (f64, String) {
    let (small, _) = size(p);
    match p.law {
        PieceLaw::Rigid => (if claw { 0.6 * IN } else { 0.375 * IN }, format!("{} is hard, so the wheels have to give: soft ones, squeezed a little.", p.name)),
        PieceLaw::Foam { .. } => (if claw { 0.13 * small } else { 0.17 * small }, format!("{} is foam: squeezed a lot, it doesn't slip.", p.name)),
        PieceLaw::Inflated { .. } => (if claw { 0.06 * small } else { 0.05 * small }, format!("{} is full of air: it presses back over a wide patch, so a light squeeze holds it.", p.name)),
    }
}

fn inches(m: f64) -> String { let s = format!("{:.1}", m / IN); format!("{} in", s.trim_end_matches(".0")) }

/// The robot with nothing on it.
fn bare(r: &Robot) -> Robot {
    let mut b = Robot::new("bare");
    b.frame = r.frame.clone();
    b.drivetrain = r.drivetrain.clone();
    if let Some(l) = b.link_mut(model::CHASSIS) { *l = model::chassis_link(&r.frame); }
    b
}

/// Sizes a mechanism to a piece: wheels, squeeze, gap, width and speed. None if it has no size to fit.
pub fn fit(t: &Template, piece: &str, r: &Robot, g: Option<&GamePack>, lib: &Library) -> Option<Fit> {
    let p = lib.piece(piece)?;
    let (small, long) = size(p);
    let mut t = t.clone();
    let mut why = vec![];
    let most = g.and_then(|g| g.limits.iter().find(|l| l.piece == piece)).map(|l| l.held);
    let inner = r.frame.width - 0.045;
    let on_chassis = t.mount.on.is_none();
    match &mut t.params {
        Params::Intake { .. } => {
            let (press, reason) = squeeze(p, false);
            let width = inner.max(long + 0.03).min(0.75);
            let make = |wheel: &str, ramp: f64| {
                let mut t = t.clone();
                let rr = wheel_radius(lib, wheel);
                if let Params::Intake { height, width: w, ramp_deg, wheel: x, wheels_per_roller, motor, ratio, mass, abreast, .. } = &mut t.params {
                    *height = small - press + rr;
                    *w = width;
                    *ramp_deg = ramp;
                    *x = wheel.into();
                    *wheels_per_roller = (width / 0.125f64.min(0.7 * small)).ceil() as u32;
                    // the rollers' surface at twice the robot's speed or better
                    let free = lib.motor(motor).map_or(600.0, |m| m.constants().free);
                    let robot = r.drivetrain.as_ref().map_or(4.5, |d| d.max_speed);
                    *ratio = ((free * rr / (2.0 * robot)) * 4.0).floor().max(4.0) / 4.0;
                    // 10 to 16 lb is what teams publish
                    *mass = 5.0 * width / 0.5;
                    *abreast = if most.is_some_and(|n| n < 2) || long > small * 1.3 { 1 } else { ((width / (1.02 * small)).floor() as u32).clamp(1, 8) };
                }
                t
            };
            // The bigger wheel and the gentler ramp are better; the size limit decides.
            let reach = |t: &Template| {
                let mut b = bare(r);
                let id = templates::add(&mut b, t.clone()).ok()?;
                let mut v = Values::new();
                for l in &b.mechanism(id)?.links { if let Some(j) = b.joint_of(*l) && j.range.is_some() { v.insert(j.id, 0.0); } }
                g.is_none_or(|g| legal(&b, lib, g, &v, false).is_ok()).then_some(())
            };
            let tries: Vec<(&str, f64)> = ["am-compliant-4in-35a", "am-compliant-3in-35a", "am-compliant-2in-35a"].iter().flat_map(|w| [30.0, 35.0, 40.0, 45.0, 50.0, 55.0].map(|a| (*w, a))).collect();
            let (wheel, ramp) = if on_chassis { tries.iter().copied().find(|(w, a)| reach(&make(w, *a)).is_some()).unwrap_or(tries[0]) } else { tries[0] };
            let made = make(wheel, ramp);
            t = made;
            why.push(reason);
            why.push(format!("{} of squeeze, with {}.", inches(press), lib.wheel(wheel).map_or(wheel.to_string(), |w| w.name.clone())));
            if (wheel, ramp) != tries[0] && let Some(size) = g.and_then(|g| g.robot_size.as_ref()) { why.push(format!("Small wheels and a {ramp:.0}° ramp keep it within the {:.0} in. it may reach out.", size.extension / IN)); }
            if let Params::Intake { ratio, width, abreast, .. } = &t.params {
                why.push(format!("As wide as the frame lets it ({}), so you don't have to line up.", inches(*width)));
                why.push(format!("{ratio}:1 turns the rollers at twice the robot's top speed, so they outrun a piece you drive at."));
                if *abreast > 1 { why.push(format!("It takes {abreast} side by side.")); }
            }
        }
        Params::Claw { width, gap, depth, open_plates, wheel, mass, .. } => {
            let (press, reason) = squeeze(p, true);
            *wheel = "am-compliant-2in-35a".into();
            *gap = small - press;
            *width = long + if long > small * 1.3 { 0.6 * IN } else { 0.02 };
            // deep enough for the piece to seat with its middle just past the rollers
            *depth = (0.010 + small / 2.0 + 0.25 * IN) / 0.75;
            if small < 0.2 { *depth = depth.max(0.13); }
            *open_plates = false;
            *mass = 1.6 + 1.4 * *width;
            why.push(reason);
            why.push(format!("A {} gap: {} of squeeze from both sides together.", inches(*gap), inches(press)));
            why.push(format!("{} wide and {} deep: the piece goes in up to its middle, and no further.", inches(*width), inches(*depth)));
        }
        Params::Shooter { width, gap, .. } => {
            let part = match p.law { PieceLaw::Rigid => 0.03, PieceLaw::Foam { .. } => 0.13, PieceLaw::Inflated { .. } => 0.1 };
            *gap = small * (1.0 - part);
            *width = if long > small * 1.3 { long + 0.02 } else { (small * 1.15).max(*width).min(inner) };
            why.push(format!("The hood is {} from the flywheel, {:.0} % less than a {} across, so the wheel grips it.", inches(*gap), part * 100.0, p.name));
        }
        Params::Hopper { length, width, height, piece: d, rollers, .. } => {
            *d = small;
            *width = inner;
            *rollers = ((*length / 0.13).round() as u32).clamp(1, 12);
            *height = height.max(small * 1.3);
            why.push(format!("As wide as the frame ({}), with a powered floor: pieces sit still in a hopper with a passive one.", inches(*width)));
        }
        Params::Indexer { width, gap, piece: d, .. } => {
            let (press, _) = squeeze(p, true);
            *d = small;
            *gap = small - press;
            *width = long + 0.03;
            why.push(format!("One {} at a time, squeezed {}.", p.name, inches(press)));
        }
        Params::Roller { wheel, .. } => {
            *wheel = "am-compliant-4in-35a".into();
            let (press, reason) = squeeze(p, false);
            why.push(reason);
            why.push(format!("Put it {} above what the piece rides on, for {} of squeeze.", inches(small - press + wheel_radius(lib, wheel)), inches(press)));
        }
        _ => return None,
    }
    Some(Fit { template: t, why })
}

/// An intake on the Bench's stand, out and running, in full physics, with this piece coming at it a
/// little off centre: a robot driving at 1.5 m/s.
pub fn on_the_bench(t: &Template, piece: &str) -> Option<model::Project> {
    let mut b = model::Project::new("Bench");
    b.robot.drivetrain = None;
    let mut t = t.clone();
    t.mount.on = None;
    templates::add(&mut b.robot, t).ok()?;
    b.force_fidelity = Some(model::Fidelity::Full);
    b.bench.piece = piece.into();
    b.bench.speed = 1.5;
    b.bench.offset_spread = 0.05;
    Some(b)
}

/// One setup tried on the Bench.
#[derive(Debug, Clone)]
pub struct Tried {
    pub wheel: String,
    /// m
    pub squeeze: f64,
    pub took: usize,
    pub of: usize,
    /// of the throws at this wheel's next squeezes up and down, how many went in too: 1 is a setup
    /// that still works when it's built a little off (a side that wasn't tried counts as a miss)
    pub forgives: f64,
    /// seconds to take one, and the rollers' mean current while they touch it, of the throws it took
    pub seconds: f64,
    pub amps: f64,
    pub template: Template,
}

/// Tries every soft wheel of this intake's size at four squeezes, driving at the piece at 1, 2 and
/// 3 m/s, twice each, in full physics. Best first: the most taken, then the most forgiving, then the
/// quickest for the least current.
pub fn best(t: &Template, piece: &str, lib: &Library) -> Vec<Tried> {
    let (Some(p), Params::Intake { wheel, .. }) = (lib.piece(piece), &t.params) else { return vec![] };
    let (small, _) = size(p);
    let across = 2.0 * wheel_radius(lib, wheel);
    let wheels: Vec<&library::Wheel> = lib.wheels.iter().filter(|w| (2.0 * w.radius() - across).abs() < 0.15 * IN && ["compliant", "flex", "star", "urethane", "stealth"].iter().any(|k| w.id.contains(k)) && w.durometer_a > 0.0).collect();
    const SPEEDS: [f64; 3] = [1.0, 2.0, 3.0];
    const THROWS: usize = 6;
    let setups: Vec<(String, f64, Template)> = wheels.iter().flat_map(|w| [0.25, 0.5, 0.75, 1.0].map(|q| (w, q * IN))).filter(|(w, q)| *q < 0.35 * small && *q < 0.8 * w.radius()).map(|(w, q)| {
        let mut t = t.clone();
        if let Params::Intake { height, wheel, .. } = &mut t.params { *height = small - q + w.radius(); *wheel = w.id.clone(); }
        (w.id.clone(), q, t)
    }).collect();
    let throws: Vec<(usize, usize)> = (0..setups.len()).flat_map(|i| (0..THROWS).map(move |k| (i, k))).collect();
    let trials: Vec<(usize, Option<crate::bench::Trial>)> = throws.par_iter().map(|(i, k)| (*i, on_the_bench(&setups[*i].2, piece).and_then(|mut b| { b.bench.speed = SPEEDS[k % 3]; crate::bench::trial(&b, lib, None, 1 + *k as u64).ok() }))).collect();
    let mut out: Vec<Tried> = setups.into_iter().enumerate().map(|(i, (wheel, squeeze, template))| {
        let took: Vec<&crate::bench::Trial> = trials.iter().filter(|x| x.0 == i).filter_map(|x| x.1.as_ref()).filter(|x| x.acquired).collect();
        let mean = |f: &dyn Fn(&crate::bench::Trial) -> f64| took.iter().map(|x| f(x)).fold(0.0, |a, b| a + b) / took.len().max(1) as f64;
        Tried { wheel, squeeze, took: took.len(), of: THROWS, forgives: 0.0, seconds: mean(&|x| x.time_in.unwrap_or(0.0)), amps: mean(&|x| x.mean_current), template }
    }).collect();
    for i in 0..out.len() {
        let near: Vec<f64> = out.iter().filter(|x| x.wheel == out[i].wheel && x.squeeze != out[i].squeeze && (x.squeeze - out[i].squeeze).abs() < 0.3 * IN).map(|x| x.took as f64 / x.of as f64).collect();
        out[i].forgives = near.iter().sum::<f64>() / 2.0;
    }
    let cost = |x: &Tried| x.seconds + x.amps / 100.0;
    out.sort_by(|a, b| b.took.cmp(&a.took).then(b.forgives.total_cmp(&a.forgives)).then(cost(a).total_cmp(&cost(b))));
    out
}

/// Whether `fit` does anything for a mechanism.
pub fn can_fit(kind: MechKind) -> bool { matches!(kind, MechKind::Intake | MechKind::Claw | MechKind::Shooter | MechKind::Hopper | MechKind::Indexer | MechKind::Roller) }

// ---------------------------------------------------------------- ways to do it

/// A way to do a job: the robot with it done.
#[derive(Debug, Clone)]
pub struct Way {
    pub name: String,
    pub why: Vec<String>,
    pub robot: Robot,
    /// what it adds or changes
    pub parts: Vec<Id>,
    /// it only sets things up: the app can't check that it does the job
    pub open: bool,
    /// the jobs the robot did before and can't with this
    pub gives_up: Vec<String>,
}

/// A robot being added to.
struct Maker<'a> { s: &'a Season, lib: &'a Library, r: Robot, parts: Vec<Id>, why: Vec<String> }

impl<'a> Maker<'a> {
    fn new(s: &'a Season, lib: &'a Library, r: &Robot) -> Self { Maker { s, lib, r: r.clone(), parts: vec![], why: vec![] } }

    /// Adds a mechanism without its stock positions: `teach` gives it ones for this game.
    fn add(&mut self, t: Template) -> Option<Id> {
        let keep: Vec<Id> = self.r.controls.presets.iter().map(|p| p.id).collect();
        let folds = matches!(t.params, Params::Intake { deploy: true, .. });
        let id = templates::add(&mut self.r, t).ok()?;
        if !folds {
            self.r.controls.presets.retain(|p| keep.contains(&p.id));
            let left: Vec<Id> = self.r.controls.presets.iter().map(|p| p.id).collect();
            self.r.controls.bindings.retain(|b| !matches!(b.action, Action::Preset { preset } if !left.contains(&preset)));
        }
        templates::connect(&mut self.r, id);
        self.parts.push(id);
        Some(id)
    }

    /// Adds a claw on a wrist, arm or lift, with buttons for all it can do.
    fn claw(&mut self, mut t: Template, on: Option<Id>, piece: &str) -> Option<Id> {
        t.mount = Mount { on, offset: [0.0; 3], rotation_deg: [0.0; 3] };
        let id = self.add(t)?;
        self.name(id, &format!("{} claw", piece_name(self.lib, piece)));
        Some(id)
    }

    fn fit(&mut self, t: Template, piece: &str) -> Template {
        match fit(&t, piece, &self.r, Some(&self.s.pack), self.lib) { Some(f) => { self.why.extend(f.why); f.template } None => t }
    }

    /// A named position with these joint values, on the next free button.
    fn position(&mut self, link: Id, name: &str, v: &Values) {
        let targets: Vec<PresetTarget> = Chain::new(&self.r, link).driven.iter().map(|(j, d, _)| PresetTarget { drive: *d, value: (v.get(j).copied().unwrap_or(0.0) * 1e4).round() / 1e4 }).collect();
        // one Home for the whole robot
        if name == "Home" && let Some(p) = self.r.controls.presets.iter_mut().find(|p| p.name == name) {
            for t in targets { if !p.targets.iter().any(|x| x.drive == t.drive) { p.targets.push(t); } }
            return;
        }
        if targets.is_empty() { return; }
        // the same job again, with the robot changed since
        if let Some(p) = self.r.controls.presets.iter_mut().find(|p| p.name == name) { p.targets = targets; return; }
        // out of buttons: Home puts the intake away too
        if self.spare_buttons() == 0 && let Some(away) = self.r.controls.presets.iter().find(|p| p.name == "Intake in").cloned() && let Some(home) = self.r.controls.presets.iter_mut().find(|p| p.name == "Home") {
            for t in &away.targets { if !home.targets.iter().any(|x| x.drive == t.drive) { home.targets.push(t.clone()); } }
            self.r.controls.presets.retain(|p| p.id != away.id);
            self.r.controls.bindings.retain(|b| !matches!(b.action, Action::Preset { preset } if preset == away.id));
        }
        if self.spare_buttons() == 0 { return; }
        let id = self.r.id();
        self.r.controls.presets.push(Preset { reef_gap: model::default_reef_gap(), id, name: name.into(), targets });
        templates::assign_preset_buttons(&mut self.r);
    }

    /// Gives a mechanism a button for everything it can do with a piece: this job first, then going
    /// home, then the rest while buttons last.
    fn teach(&mut self, id: Id, piece: &str, first: &Need) -> Option<()> {
        let p = self.lib.piece(piece)?.clone();
        let m = self.r.mechanism(id)?.clone();
        let h = m.holders.first()?.clone();
        if launcher(&h).is_some() { return Some(()); }
        let mut needs = vec![first.clone(), Need::Floor(piece.into()), Need::Feeder(piece.into())];
        // the most valuable goals first
        let mut goals: Vec<usize> = (0..self.s.goals.len()).filter(|i| self.s.goals[*i].piece == piece).collect();
        goals.sort_by(|a, b| self.s.goals[*b].points[1].total_cmp(&self.s.goals[*a].points[1]));
        needs.extend(goals.into_iter().map(Need::Goal));
        let home = Chain::new(&self.r, h.link).start;
        for (k, need) in needs.iter().enumerate() {
            if k == 1 { self.position(h.link, "Home", &home); }
            // something else may get the piece already, and one position may do for two jobs when
            // buttons are short
            let done = self.s.does(&self.r, self.lib, need);
            if done.done && (done.by != Some(id) || self.spare_buttons() < 4) { continue; }
            let found = match need {
                Need::Floor(_) => self.s.floor(&self.r, self.lib, &m, &p).map(|v| (format!("{} off the carpet", p.name), v)),
                Need::Feeder(_) => self.s.fed(&self.r, self.lib, &m, &p).map(|v| (format!("Take {}", p.name), v)),
                Need::Goal(i) => reaches(&self.r, self.lib, self.s, &h, &self.s.goals[*i]).ok().map(|v| (format!("Score {}", self.s.goals[*i].kind), v)),
                _ => None,
            };
            if let Some((name, v)) = found { self.position(h.link, &name, &v); }
        }
        Some(())
    }

    /// Slides what a mechanism stands on forward until nothing sticks out behind the frame; returns
    /// where it was at `x` and is now.
    fn pull_in(&mut self, id: Id, x: f64) -> f64 {
        let out = Measurements::measure(&self.r, self.lib, &self.r.poses_at(&self.r.start_values())).sides[1].metres;
        if out <= 0.0 { return x; }
        let mut root = id;
        while let Some(on) = self.r.mechanism(root).and_then(|m| m.template.as_ref()?.mount.on) { root = on; }
        let Some(mut t) = self.r.mechanism(root).and_then(|m| m.template.clone()) else { return x };
        t.mount.offset[0] += out + 0.003;
        let _ = templates::rebuild(&mut self.r, root, t);
        x + out + 0.003
    }

    /// Stretches the elevator a mechanism rides on until it reaches a goal.
    fn taller(&mut self, id: Id, goal: &Goal) -> bool {
        let Some((lift, t)) = self.r.mechanism(id).and_then(|m| self.s.under(&self.r, m)) else { return false };
        for step in 0..=36 {
            let mut t = t.clone();
            let Params::Elevator { stages, travel, height, .. } = &mut t.params else { return false };
            *travel += 0.05 * step as f64;
            let n = (*travel / (*height - 0.2)).ceil() as u32;
            if n > 4 { return false; }
            *stages = n.max(*stages);
            let (travel, stages) = (*travel, *stages);
            let mut r = self.r.clone();
            if step > 0 && templates::rebuild(&mut r, lift, t).is_err() { return false; }
            let Some(m) = r.mechanism(id) else { return false };
            if reaches(&r, self.lib, self.s, &m.holders[0], goal).is_err() { continue; }
            if step > 0 {
                self.why.push(format!("Its elevator gets {} of travel, in {stages} {}.", inches(travel), if stages == 1 { "stage" } else { "stages" }));
                if !self.parts.contains(&lift) { self.parts.push(lift); }
                self.r = r;
            }
            return true;
        }
        false
    }

    /// How tall it starts, m.
    fn height(&self) -> f64 { Measurements::measure(&self.r, self.lib, &self.r.poses_at(&self.r.start_values())).height() }

    fn spare_buttons(&self) -> usize { templates::POSITION_BUTTONS.iter().filter(|b| !self.r.controls.bindings.iter().any(|x| x.button == **b)).count() }

    /// Names a mechanism for what it does.
    fn name(&mut self, id: Id, name: &str) {
        let name = templates::free_name(&self.r, id, name);
        if let Some(m) = self.r.mechanism_mut(id) { m.name = name; }
    }

    /// Hands a piece on to a mechanism from whatever picks it up and would otherwise keep it, even
    /// if a human player can feed it too.
    fn link_up(&mut self, id: Id, piece: &str) {
        let Some(p) = self.lib.piece(piece).cloned() else { return };
        let from = self.r.mechanisms.iter().find(|m| m.id != id && takes(m, &p, self.lib).is_ok() && m.pass.as_ref().is_some_and(|x| x.to.is_none()) && self.s.gets(&self.r, self.lib, m, &p)).map(|m| m.id);
        if let Some(x) = from.and_then(|f| self.r.mechanism_mut(f)).and_then(|m| m.pass.as_mut()) { x.to = Some(id); }
    }

    /// The way, if this robot does the job and still starts inside the limits.
    fn done(self, name: &str, need: &Need) -> Option<Way> {
        if !self.s.does(&self.r, self.lib, need).done { return None; }
        self.open(name).map(|w| Way { open: false, ..w })
    }

    fn open(mut self, name: &str) -> Option<Way> {
        legal(&self.r, self.lib, &self.s.pack, &self.r.start_values(), true).ok()?;
        if let Some(most) = self.s.pack.robot_size.as_ref().and_then(|x| x.weight) && self.r.inspection_mass() > most {
            self.why.push(format!("Heavy: your robot would weigh {:.0} lb, and {:.0} is the most.", self.r.inspection_mass() / library::LB, most / library::LB));
        }
        Some(Way { name: name.into(), why: self.why, robot: self.r, parts: self.parts, open: true, gives_up: vec![] })
    }
}

/// An intake that would keep this piece hands it to a claw that takes it. Returns the claw's name.
pub fn hand_over(r: &mut Robot, lib: &Library, piece: &str) -> Option<String> {
    let p = lib.piece(piece)?;
    let claw = r.mechanisms.iter().find(|m| m.kind == MechKind::Claw && takes(m, p, lib).is_ok()).map(|m| (m.id, m.name.clone()))?;
    let from = r.mechanisms.iter_mut().find(|m| m.kind == MechKind::Intake && takes(m, p, lib).is_ok() && m.pass.as_ref().is_some_and(|x| x.to.is_none()))?;
    from.pass.as_mut()?.to = Some(claw.0);
    Some(claw.1)
}

fn lifts(kind: MechKind) -> bool { matches!(kind, MechKind::Elevator | MechKind::Arm | MechKind::FourBar) }

impl Season {
    fn start_height(&self) -> f64 { self.pack.robot_size.as_ref().map_or(1.2, |s| s.start_height) - SPARE }
    /// as tall as it may ever be
    fn ceiling(&self) -> f64 { let s = self.pack.robot_size.as_ref(); s.and_then(|s| s.operating_height).map_or(f64::INFINITY, |h| h - SPARE) }

    /// A mechanism fresh from the catalogue, on the chassis or on what carries it: sized for the
    /// piece, and small and far enough in to start inside this game's limits.
    pub fn start(&self, kind: MechKind, on: Option<Id>, piece: &str, r: &Robot, lib: &Library) -> Option<Fit> {
        let mut t = Template::default_for(kind)?;
        t.mount.on = on;
        if on.is_some() { t.mount.offset = [0.0; 3]; }
        // these usually ride on something: alone, they go where they can be seen
        else if matches!(kind, MechKind::Claw | MechKind::Wrist | MechKind::Telescope) { t.mount.offset = [0.1, 0.0, 0.4]; }
        let mut why = vec![];
        if let Some(f) = fit(&t, piece, r, Some(&self.pack), lib) { t = f.template; why = f.why; }
        let Some(size) = self.pack.robot_size.as_ref().filter(|_| on.is_none()) else { return Some(Fit { template: t, why }) };
        // by itself, so a robot that's already too big doesn't squash it
        let b = bare(r);
        let limits = Limits::for_pose(size, true);
        let (first, name) = (t.clone(), kind.label().to_lowercase());
        let mut fits = false;
        for _ in 0..40 {
            let mut x = b.clone();
            if templates::add(&mut x, t.clone()).is_err() { break; }
            let m = Measurements::measure(&x, lib, &x.poses_at(&x.start_values()));
            if limits.fits(&m) { fits = true; break; }
            let tall = m.height() - limits.height.unwrap_or(f64::INFINITY);
            if tall > 0.0 {
                let drop = tall + 0.003;
                match &mut t.params {
                    Params::Elevator { height, travel, stages, .. } => { *height -= drop; *travel = travel.min(*stages as f64 * (*height - 0.2)); if *height < 0.35 { break; } }
                    Params::Arm { length, .. } | Params::FourBar { length, .. } if t.mount.offset[2] - drop < 0.15 => *length *= 0.92,
                    _ => t.mount.offset[2] -= drop,
                }
            }
            for (side, (axis, way)) in [(0, -1.0), (0, 1.0), (1, -1.0), (1, 1.0)].into_iter().enumerate() {
                let out = m.sides[side].metres - limits.extension;
                if out > 0.0 { t.mount.offset[axis] += way * (out + 0.003); }
            }
        }
        if !fits { why.push(format!("This {name} is too big to start inside {}'s limits, even folded up: make it smaller.", self.pack.name)); return Some(Fit { template: first, why }); }
        if let (Params::Elevator { height: a, .. }, Params::Elevator { height: b, .. }) = (&first.params, &t.params) && a != b { why.push(format!("{} tall, so it starts under {}'s {:.0} in.", inches(*b), self.pack.name, size.start_height / IN)); }
        else if t.mount.offset != first.mount.offset { why.push(format!("Placed where it starts inside {}'s limits.", self.pack.name)); }
        Some(Fit { template: t, why })
    }

    /// A robot that does these jobs, from a bare drivetrain: the first way for each, in order.
    pub fn make(&self, name: &str, needs: &[Need], lib: &Library) -> Robot {
        let mut r = Robot::new(name);
        for need in needs { if let Some(w) = self.ways(&r, lib, need).into_iter().next() { r = w.robot; } }
        r.name = name.into();
        r
    }

    /// Ways to do a job, best first, each already checked. Empty: none that the app knows.
    pub fn ways(&self, r: &Robot, lib: &Library, need: &Need) -> Vec<Way> {
        let mut out: Vec<Way> = vec![];
        let answer = self.does(r, lib, need);
        if answer.done { return out; }
        let piece = match need { Need::Floor(p) | Need::Feeder(p) | Need::Carry(p) => p.clone(), Need::Goal(i) => self.goals[*i].piece.clone(), Need::Task(_) => String::new() };
        // first, with what's already there
        out.extend(self.with_what_it_has(r, lib, need, &piece, true));
        match need {
            Need::Floor(_) => {
                out.extend(self.intake(r, lib, need, &piece));
                if self.has_lift(r).is_none() { out.extend(self.swinging(r, lib, need, &piece)); }
            }
            Need::Feeder(_) => {
                if self.most(&piece).is_none_or(|n| n >= 4) { out.extend(self.hopper(r, lib, need, &piece)); }
                if self.has_lift(r).is_none() { out.extend(self.flip_out(r, lib, need, &piece)); out.extend(self.swinging(r, lib, need, &piece)); }
            }
            Need::Carry(_) => out.extend(self.hopper(r, lib, need, &piece)),
            Need::Goal(i) => {
                let goal = &self.goals[*i];
                if self.has_lift(r).is_none() && lib.piece(&piece).is_none_or(|p| self.flips(r, lib, p).is_none()) {
                    if goal.low < 0.9 { out.extend(self.flip_out(r, lib, need, &piece)); }
                    out.extend(self.elevator(r, lib, need, &piece, 0.0));
                    out.extend(self.swinging(r, lib, need, &piece));
                }
                out.extend(self.shooter(r, lib, need, &piece, goal));
            }
            Need::Task(i) => out.extend(self.hook(r, lib, need, *i)),
        }
        out.truncate(4);
        out
    }

    /// Why `ways` has nothing for a job.
    pub fn no_way(&self, need: &Need) -> String {
        match need {
            Need::Task(i) if matches!(self.pack.tasks.get(*i).map(|t| &t.does), Some(Doing::Climb { .. })) => "One pull can't lift it that far: it takes a climber that lets go of one bar and grabs the next. The app can't play that yet.".into(),
            _ => "The app has no ready way to do this with the robot as it is. Build your own from the Mechanisms and Parts lists.".into(),
        }
    }

    fn has_lift<'r>(&self, r: &'r Robot) -> Option<&'r Mechanism> { r.mechanisms.iter().find(|m| lifts(m.kind) && m.template.as_ref().is_some_and(|t| t.mount.on.is_none())) }

    fn with_what_it_has(&self, r: &Robot, lib: &Library, need: &Need, piece: &str, rebuild: bool) -> Vec<Way> {
        let mut out = vec![];
        let Some(p) = lib.piece(piece) else { return out };
        // a button it hasn't got, or a hand-off
        for m in r.mechanisms.iter().filter(|m| m.pickup.is_some() && takes(m, p, lib).is_ok()) {
            let mut k = Maker::new(self, lib, r);
            k.parts.push(m.id);
            k.link_up(m.id, piece);
            let _ = k.teach(m.id, piece, need);
            k.why.push(format!("Your {} already reaches: this gives it a button for each thing it can do with {}.", m.name, p.name));
            if let Some(w) = k.done(&format!("Use your {}", m.name), need) { out.push(w); return out; }
        }
        // a taller elevator
        if let Need::Goal(i) = need {
            for m in r.mechanisms.iter().filter(|m| m.pickup.is_some() && takes(m, p, lib).is_ok()) {
                let mut k = Maker::new(self, lib, r);
                if !k.taller(m.id, &self.goals[*i]) { continue; }
                k.link_up(m.id, piece);
                let _ = k.teach(m.id, piece, need);
                if let Some(w) = k.done("Make your elevator taller", need) { out.push(w); break; }
            }
        }
        // a mechanism of the right kind, but the wrong size
        if out.is_empty() && let Need::Floor(_) = need {
            for m in r.mechanisms.iter().filter(|m| m.kind == MechKind::Intake && takes(m, p, lib).is_err()) {
                // one that another piece needs stays as it is
                if self.pack.pieces.iter().map(|x| &x.piece).any(|x| x != piece && lib.piece(x).is_some_and(|x| takes(m, x, lib).is_ok())) { continue; }
                let Some(t) = &m.template else { continue };
                let mut k = Maker::new(self, lib, r);
                let t = k.fit(t.clone(), piece);
                if templates::rebuild(&mut k.r, m.id, t).is_err() { continue; }
                k.parts.push(m.id);
                if let Some(w) = k.done(&format!("Fit your {} to {}", m.name, p.name), need) { out.push(w); }
            }
        }
        // a claw for this piece on the lift that's there
        if out.is_empty() && matches!(need, Need::Goal(_) | Need::Floor(_) | Need::Feeder(_)) && let Some(lift) = self.has_lift(r) {
            // out over the bumper, as far as this piece's goals need if it still folds up inside,
            // and wherever it does the most
            let furthest = self.goals.iter().filter(|g| g.piece == piece).map(|g| g.past).fold(0.05, f64::max);
            let this = match need { Need::Goal(i) => self.goals[*i].past, _ => 0.05 };
            let all = self.jobs.iter().filter(|j| self.about(&j.need, piece)).count();
            let mut best: Option<(usize, Way)> = None;
            let mut ups = vec![0.0, 0.15, 0.3, -0.1, -0.2, -0.3];
            let mut n_up = 0;
            'tries: while n_up < ups.len() {
                let up = ups[n_up];
                n_up += 1;
                for past in [furthest, this] {
                    let mut k = Maker::new(self, lib, r);
                    let claw = k.fit(Template::claw_default(), piece);
                    let half = claw_half(lib, &claw);
                    let pivot = templates::tip(r, lift)[0] + half - 0.02;
                    let long = if lift.kind == MechKind::Elevator { (front(r) + past + 0.02 - pivot - holds(&claw)).clamp(0.08, 0.7) } else { 0.2 };
                    let Some(wrist) = k.wrist(Some(lift.id), [half - 0.02, 0.0, up], long) else { continue };
                    let Some(claw) = k.claw(claw, Some(wrist), piece) else { continue };
                    if let Need::Goal(i) = need { k.taller(claw, &self.goals[*i]); }
                    k.link_up(claw, piece);
                    let _ = k.teach(claw, piece, need);
                    // it reaches the goal but not the carpet: something has to hand it pieces
                    if lib.piece(piece).is_some_and(|p| !self.supplied(&k.r, lib, claw, p, 0)) && self.intake_missing(&k.r, lib, piece) {
                        self.with_intake(&mut k, piece);
                        self.hand_to_claw(&mut k, piece);
                    }
                    // as high as it folds up under the starting height
                    let over = k.height() - self.start_height();
                    if up == 0.0 && over > 0.0 { ups.insert(n_up, -over - 0.002); }
                    let n = self.count(&k.r, lib, piece);
                    if best.as_ref().is_some_and(|(b, _)| n <= *b) { continue; }
                    if let Some(w) = k.done(&format!("A {} claw on your {}", p.name, lift.name), need) { best = Some((n, w)); if n == all { break 'tries; } }
                }
            }
            out.extend(best.map(|x| x.1));
        }
        // a lift that can't be stretched far enough, or has no room
        if out.is_empty() && rebuild { if let Some(lift) = self.has_lift(r).or_else(|| self.flips(r, lib, p)) { out.extend(self.swap(r, lib, need, lift)); } }
        out
    }

    /// The lift again from scratch, as an elevator with room for every claw it needs, and everything
    /// the robot already did put back on it. What doesn't fit, the way says it gives up.
    fn swap(&self, r: &Robot, lib: &Library, need: &Need, lift: &Mechanism) -> Option<Way> {
        let mut left = r.clone();
        let mut out = vec![lift.id];
        while let Some(id) = out.pop() { out.extend(templates::riders(&left, id)); left.remove_mechanism(id); }
        left.controls.presets.retain(|p| !p.targets.is_empty());
        // this job, then what's lost: the highest goals first, as they size the elevator
        let had: Vec<&Job> = self.jobs.iter().filter(|j| self.does(r, lib, &j.need).done).collect();
        let mut jobs: Vec<&Job> = self.jobs.iter().filter(|j| j.need == *need || had.iter().any(|h| h.need == j.need) && !self.does(&left, lib, &j.need).done).collect();
        let height = |j: &Job| match &j.need { Need::Goal(i) => self.goals[*i].at[2], _ => -1.0 };
        jobs.sort_by(|a, b| height(b).total_cmp(&height(a)));
        let base = jobs.iter().find(|j| matches!(j.need, Need::Goal(_)))?;
        let pieces: Vec<&str> = jobs.iter().filter_map(|j| self.piece_of(&j.need)).collect();
        let room = pieces.iter().filter_map(|p| Some(claw_half(lib, &fit(&Template::claw_default(), p, &left, Some(&self.pack), lib)?.template))).fold(0.0, f64::max);
        let mut way = self.elevator(&left, lib, &base.need, self.piece_of(&base.need)?, room)?;
        // (this job before the others, once there's something to put it on)
        jobs.sort_by_key(|j| j.need != *need);
        for j in jobs {
            if self.does(&way.robot, lib, &j.need).done { continue; }
            let Some(more) = self.with_what_it_has(&way.robot, lib, &j.need, self.piece_of(&j.need).unwrap_or(""), false).into_iter().next() else { continue };
            way.parts.extend(more.parts.into_iter().filter(|p| !way.parts.contains(p)).collect::<Vec<_>>());
            way.robot = more.robot;
        }
        if !self.does(&way.robot, lib, need).done { return None; }
        way.gives_up = had.iter().filter(|j| !self.does(&way.robot, lib, &j.need).done).map(|j| j.title.clone()).collect();
        let old = lift.kind == MechKind::Elevator;
        way.name = if old { format!("Rebuild your {} with more room", lift.name) } else { format!("Swap your {} for an elevator", lift.name) };
        way.why = vec![if old { "It moves back in the frame, so the claws on it both fold up inside.".into() } else { format!("Your {} can't do this one, and an elevator can.", lift.name) }];
        way.why.push(if way.gives_up.is_empty() { "It still does everything your robot did.".into() } else { format!("It gives up: {}.", way.gives_up.join("; ")) });
        Some(way)
    }

    /// The wrist on the chassis that carries a claw for this piece, if there's one.
    fn flips<'r>(&self, r: &'r Robot, lib: &Library, p: &Piece) -> Option<&'r Mechanism> {
        r.mechanisms.iter().find(|m| m.kind == MechKind::Wrist && m.template.as_ref().is_some_and(|t| t.mount.on.is_none()) && templates::riders(r, m.id).iter().any(|c| r.mechanism(*c).is_some_and(|c| c.kind == MechKind::Claw && takes(c, p, lib).is_ok())))
    }

    fn piece_of<'n>(&'n self, need: &'n Need) -> Option<&'n str> {
        match need { Need::Floor(p) | Need::Feeder(p) | Need::Carry(p) => Some(p), Need::Goal(i) => Some(&self.goals[*i].piece), Need::Task(_) => None }
    }

    /// The elevator a mechanism rides on, if any.
    fn under(&self, r: &Robot, m: &Mechanism) -> Option<(Id, Template)> {
        let mut on = m.template.as_ref()?.mount.on;
        for _ in 0..r.mechanisms.len() {
            let c = r.mechanism(on?)?;
            if c.kind == MechKind::Elevator { return Some((c.id, c.template.clone()?)); }
            on = c.template.as_ref()?.mount.on;
        }
        None
    }

    fn intake(&self, r: &Robot, lib: &Library, need: &Need, piece: &str) -> Option<Way> {
        // a second one only for a piece the first can't take
        let p = lib.piece(piece)?;
        if r.mechanisms.iter().any(|m| m.kind == MechKind::Intake) || size(p).0 > 0.25 { return None; }
        let mut k = Maker::new(self, lib, r);
        let t = k.fit(Template::folding_intake(), piece);
        k.why.push("It starts folded up inside the frame, and the button that runs its rollers puts it out.".into());
        let id = k.add(t)?;
        k.name(id, &format!("{} intake", p.name));
        self.hand_to_claw(&mut k, piece);
        k.done("Folding intake", need)
    }

    /// An intake with nowhere to send its pieces hands them to a claw that takes them.
    fn hand_to_claw(&self, k: &mut Maker, piece: &str) {
        if let Some(name) = hand_over(&mut k.r, k.lib, piece) { k.why.push(format!("It hands what it picks up to your {name}.")); }
    }

    fn hopper(&self, r: &Robot, lib: &Library, need: &Need, piece: &str) -> Vec<Way> {
        if r.mechanisms.iter().any(|m| m.kind == MechKind::Hopper) { return vec![]; }
        let make = || {
            let mut k = Maker::new(self, lib, r);
            let half = r.frame.length / 2.0;
            // from the shooter's front, if there's one, to just behind the intake's pivot
            let back = r.mechanisms.iter().filter(|m| matches!(m.kind, MechKind::Shooter | MechKind::Turret)).map(|m| templates::tip(r, m)[0] + 0.15).fold(-half + 0.01, f64::max);
            let ahead = half - if r.mechanisms.iter().any(|m| m.kind == MechKind::Intake) { 0.09 } else { 0.01 };
            let bottom = r.frame.bumper_bottom + r.frame.bumper_height + 0.03;
            let mut t = Template::hopper_default();
            if let Params::Hopper { length, height, front, .. } = &mut t.params {
                *length = ahead - back - 0.01;
                // low enough for a human player to drop pieces in
                let drop = self.pack.feeders.iter().filter(|f| f.piece == piece).map(|f| f.pos[2] - 0.1).fold(0.75, f64::min);
                *height = self.start_height().min(self.ceiling()).min(drop) - bottom - 0.005;
                *front = *height * 0.55;
            }
            t.mount.offset = [(ahead + back) / 2.0, 0.0, bottom];
            let t = k.fit(t, piece);
            let id = k.add(t)?;
            let n = k.r.mechanism(id)?.holders.len();
            k.why.push(format!("It holds about {n}, and starts {} tall.", inches(bottom + match &k.r.mechanism(id)?.template.as_ref()?.params { Params::Hopper { height, .. } => *height, _ => 0.0 })));
            Some((k, id))
        };
        let mut out = vec![];
        out.extend(make().and_then(|(mut k, _)| { if self.intake_missing(r, lib, piece) && matches!(need, Need::Carry(_)) { self.with_intake(&mut k, piece); } k.done("Hopper with a powered floor", need) }));
        // the same shape as loose sheets, to make your own from
        if matches!(need, Need::Carry(_)) && let Some((mut k, id)) = make() {
            k.why.clear();
            if let Ok(parts) = templates::split(&mut k.r, id) {
                k.parts = parts;
                k.why.push("The same hopper as bare panels and rollers. Move, turn, stretch or remove each one, or draw more.".into());
                k.why.push("Only the full physics keeps pieces in loose panels, so this list can't tell how many it holds.".into());
                out.extend(k.open("Bare panels to build your own"));
            }
        }
        out
    }

    fn intake_missing(&self, r: &Robot, lib: &Library, piece: &str) -> bool { !self.does(r, lib, &Need::Floor(piece.into())).done && !r.mechanisms.iter().any(|m| m.kind == MechKind::Intake) }

    /// Something to put pieces in it.
    fn with_intake(&self, k: &mut Maker, piece: &str) {
        let before = k.why.len();
        let t = k.fit(Template::folding_intake(), piece);
        k.why.truncate(before);
        let Some(id) = k.add(t) else { return };
        k.name(id, &format!("{} intake", piece_name(k.lib, piece)));
        k.why.push("With a folding intake to fill it.".into());
    }

    fn flip_out(&self, r: &Robot, lib: &Library, need: &Need, piece: &str) -> Option<Way> {
        let mut best = None;
        for i in 0..14 {
            let mut k = Maker::new(self, lib, r);
            let claw = k.fit(Template::claw_default(), piece);
            let half = claw_half(lib, &claw);
            let x = r.frame.length / 2.0 - half - SPARE;
            let z = 0.25 + 0.05 * i as f64;
            // long enough to reach over the bumper to the goal
            let past = if let Need::Goal(i) = need { self.goals[*i].past } else { 0.05 };
            let long = (front(r) + past + 0.02 - x - holds(&claw)).clamp(0.08, 0.6);
            let Some(wrist) = k.wrist(None, [x, 0.0, z], long) else { continue };
            let Some(claw) = k.claw(claw, Some(wrist), piece) else { continue };
            k.link_up(claw, piece);
            let _ = k.teach(claw, piece, need);
            k.why.push("The simplest thing that works: a claw on a pivot. It starts folded up inside the frame.".into());
            let n = self.count(&k.r, lib, piece);
            if let Some(w) = k.done("Flip-out claw", need) && best.as_ref().is_none_or(|(b, _)| n > *b) { best = Some((n, w)); }
        }
        best.map(|x| x.1)
    }

    /// Whether a job is getting or scoring this piece.
    fn about(&self, need: &Need, piece: &str) -> bool {
        match need { Need::Floor(p) | Need::Feeder(p) => p == piece, Need::Goal(i) => self.goals[*i].piece == piece, _ => false }
    }

    /// How many of a piece's jobs a robot does: ways that do more come first.
    fn count(&self, r: &Robot, lib: &Library, piece: &str) -> usize {
        self.jobs.iter().filter(|j| self.about(&j.need, piece)).filter(|j| self.does(r, lib, &j.need).done).count()
    }

    /// An elevator with a claw on it, with `room` for a claw that folds up that far from its pivot.
    fn elevator(&self, r: &Robot, lib: &Library, need: &Need, piece: &str, room: f64) -> Option<Way> {
        let Need::Goal(i) = need else { return None };
        let goal = &self.goals[*i];
        if goal.at[2] > self.ceiling() { return None; }
        let mut k = Maker::new(self, lib, r);
        let claw = k.fit(Template::claw_default(), piece);
        let half = claw_half(lib, &claw);
        let bottom = 0.09;
        let tall = (self.start_height() - bottom).min(0.95);
        // The claw folds up in front of the elevator, inside the frame.
        let room = room.max(half);
        let x = (r.frame.length / 2.0 - SPARE - room - (room - 0.02) - 0.12).min(-0.05);
        let pivot = x + 0.12 + half - 0.02;
        let past = self.goals.iter().filter(|g| g.piece == piece && g.at[2] <= goal.at[2] + 0.01).map(|g| g.past).fold(0.0, f64::max);
        let long = (front(r) + past + 0.02 - pivot - holds(&claw)).clamp(0.08, 0.6);
        let travel = (((goal.at[2] + 0.04 - bottom - 0.35 * tall) / 0.05).ceil() * 0.05).max(0.3);
        let stages = (travel / (tall - 0.2)).ceil() as u32;
        if stages > 4 { return None; }
        let mut t = Template::elevator_default();
        t.mount.offset = [x, 0.0, bottom];
        // 1x2x1/16 in. tube: about 5 lb a stage with its bearings
        if let Params::Elevator { stages: n, travel: d, height, rigging, stage_mass, carriage_mass, .. } = &mut t.params { *n = stages; *d = travel; *height = tall; *rigging = Rigging::Cascade; *stage_mass = 2.3; *carriage_mass = 2.5; }
        let lift = k.add(t)?;
        // as high as it folds up under the starting height
        let mut low = 0.0;
        let (mut k, claw) = loop {
            let mut k = Maker { r: k.r.clone(), parts: k.parts.clone(), why: k.why.clone(), ..k };
            let wrist = k.wrist(Some(lift), [half - 0.02, 0.0, -low], long)?;
            let claw = k.claw(claw.clone(), Some(wrist), piece)?;
            let over = k.height() - self.start_height();
            if over <= 0.0 || low > 0.0 { break (k, claw); }
            low = over + 0.002;
        };
        k.link_up(claw, piece);
        let _ = k.teach(claw, piece, need);
        k.why.insert(0, format!("{} of travel in {stages} {}, from {} tall at the start.", inches(travel), if stages == 1 { "stage" } else { "stages" }, inches(bottom + tall)));
        k.why.push("The claw folds up on a wrist, so it starts inside the frame.".into());
        k.done("Elevator, wrist and claw", need)
    }

    /// A claw on an arm, and on a four-bar: whichever sizes do the most with this piece.
    fn swinging(&self, r: &Robot, lib: &Library, need: &Need, piece: &str) -> Vec<Way> {
        let mut out = vec![];
        let mut base = Maker::new(self, lib, r);
        let claw = base.fit(Template::claw_default(), piece);
        let why = base.why;
        let limit = self.start_height();
        for four_bar in [false, true] {
            let mut best: Option<((usize, i64), Way)> = None;
            for zi in 0..9 { for li in 0..7 { for xi in 0..4 {
                let (z, long, x) = (0.2 + 0.08 * zi as f64, 0.25 + 0.08 * li as f64, 0.2 - 0.12 * xi as f64);
                let mut k = Maker::new(self, lib, r);
                let claw = claw.clone();
                let half = claw_half(lib, &claw);
                let carrier = if four_bar {
                    if z + long + 0.06 + half > limit || z + long * 0.98 > self.ceiling() { continue; }
                    let mut t = Template::four_bar_default();
                    if let Params::FourBar { length, min_deg, max_deg, start_deg, .. } = &mut t.params { *length = long; *min_deg = -45.0; *max_deg = 80.0; *start_deg = 80.0; }
                    t.mount.offset = [x, 0.0, z];
                    k.add(t)
                } else {
                    if z + long + depth(&claw) > limit { continue; }
                    let mut t = Template::arm_default();
                    if let Params::Arm { length, min_deg, max_deg, start_deg, .. } = &mut t.params { *length = long; *min_deg = -80.0; *max_deg = 100.0; *start_deg = 90.0; }
                    t.mount.offset = [x, 0.0, z];
                    k.add(t)
                };
                let Some(claw) = k.claw(claw, carrier, piece) else { continue };
                if legal(&k.r, lib, &self.pack, &k.r.start_values(), true).is_err() { continue; }
                // a quick look before the full check
                if let Need::Goal(i) = need { let m = k.r.mechanism(claw).cloned().unwrap(); if reaches(&k.r, lib, self, &m.holders[0], &self.goals[*i]).is_err() { continue; } }
                k.link_up(claw, piece);
                let _ = k.teach(claw, piece, need);
                let n = (self.count(&k.r, lib, piece), -((long * 100.0) as i64));
                if best.as_ref().is_some_and(|(b, _)| n <= *b) { continue; }
                k.why = why.clone();
                k.why.insert(0, if four_bar { format!("Two bars {} long keep the claw level all the way up.", inches(long)) } else { format!("One {} arm, pivoting {} up. Simple and light.", inches(long), inches(z)) });
                if let Some(w) = k.done(if four_bar { "Four-bar and claw" } else { "Arm and claw" }, need) { best = Some((n, w)); }
            } } }
            out.extend(best.map(|x| x.1));
        }
        out
    }

    fn shooter(&self, r: &Robot, lib: &Library, need: &Need, piece: &str, goal: &Goal) -> Vec<Way> {
        let mut out = vec![];
        let Some(p) = lib.piece(piece) else { return out };
        let (small, long) = size(p);
        // a goal low enough to reach into, or a piece too big to throw, isn't a shooter's
        if goal.top < 1.2 || long > 0.3 || r.mechanisms.iter().any(|m| m.kind == MechKind::Shooter) { return out; }
        for turret in [false, true] {
            let mut k = Maker::new(self, lib, r);
            let mut t = k.fit(Template::shooter_default(), piece);
            let away = (goal.past + goal.across / 2.0 + 1.4).max(2.0);
            let (gap, radius, eff) = match &mut t.params { Params::Shooter { gap, wheel, efficiency, width, .. } => { if turret { *width = small * 1.15; } (*gap, wheel_radius(lib, wheel), *efficiency) } _ => continue };
            // The plates reach half their height above the flywheel, plus the gap.
            let z = (self.start_height().min(self.ceiling()) - 0.125 - gap - 0.005).min(0.75);
            let x = -r.frame.length / 2.0 + if turret { 0.16 } else { 0.14 };
            // the flattest hood that still drops it in
            let Some((hood, speed)) = (50..=78).step_by(2).find_map(|a| {
                let angle = (a as f64).to_radians();
                let up = goal.top - (z + (radius + gap / 2.0) * angle.cos());
                // aimed at the middle between its slowest shot and its fastest
                let v = speed_for(away, angle, up)? / (1.0 + crate::world::UP_TO_SPEED) * 2.0;
                let slow = lands(v * crate::world::UP_TO_SPEED, angle, up)?;
                ((goal.across / 2.0 - (away - slow.0).abs()) * slow.1 > 0.9 * small && slow.1 > 0.8).then_some((a as f64, v))
            }) else { continue };
            if let Params::Shooter { hood_deg, .. } = &mut t.params { *hood_deg = hood; }
            if turret {
                let mut base = Template::turret_default();
                if let Params::Turret { radius, .. } = &mut base.params { *radius = 0.14; }
                base.mount.offset = [x, 0.0, z - 0.2];
                let Some(on) = k.add(base) else { continue };
                t.mount = Mount { on: Some(on), offset: [0.0, 0.0, 0.12], rotation_deg: [0.0; 3] };
            } else {
                t.mount = Mount { on: None, offset: [x, 0.0, z], rotation_deg: [0.0; 3] };
            }
            let Some(id) = k.add(t) else { continue };
            let x = k.pull_in(id, x);
            // its button turns the flywheel at the speed for that distance
            // to the nearest 50 rpm
            let turn = (speed / (radius * eff) / library::RPM / 50.0).round() * 50.0 * library::RPM;
            let shaft = k.r.mechanism(id).and_then(|m| launcher(m.holders.first()?)).map(|x| x.0);
            let Some((drive, _, _)) = shaft.and_then(|s| flywheel(&k.r, s)) else { continue };
            for b in &mut k.r.controls.bindings { if let Action::Run { drive: d, value, .. } = &mut b.action && *d == drive && *value > 0.0 { *value = turn; } }
            self.make_room(&mut k, x + 0.15);
            if self.intake_missing(&k.r, lib, piece) && !self.supplied(&k.r, lib, id, p, 0) { self.with_intake(&mut k, piece); }
            k.link_up(id, piece);
            k.why.insert(0, format!("A {hood:.0}° hood, and {:.0} rpm, drop it in from {} away (from the middle of the {}).", turn / library::RPM, feet(away), goal.kind));
            if turret { k.why.push("On a turret, so the robot can face where it's driving.".into()); }
            out.extend(k.done(if turret { "Shooter on a turret" } else { "Shooter" }, need));
        }
        out
    }

    /// Shortens a hopper that something new at the back would stand in.
    fn make_room(&self, k: &mut Maker, back: f64) {
        for m in k.r.mechanisms.clone() {
            let Some(mut t) = m.template.clone().filter(|t| t.mount.on.is_none() && t.mount.rotation_deg == [0.0; 3]) else { continue };
            let Params::Hopper { length, rollers, .. } = &mut t.params else { continue };
            let (rear, front) = (t.mount.offset[0] - *length / 2.0, t.mount.offset[0] + *length / 2.0);
            if rear >= back - 1e-6 || front - back < 0.2 { continue; }
            *length = front - back;
            *rollers = ((*length / 0.13).round() as u32).clamp(1, 12);
            t.mount.offset[0] = (front + back) / 2.0;
            if templates::rebuild(&mut k.r, m.id, t).is_ok() { k.why.push(format!("Your {} gets {} shorter to make room.", m.name, inches(back - rear))); }
        }
    }

    fn hook(&self, r: &Robot, lib: &Library, need: &Need, i: usize) -> Vec<Way> {
        let Some(Doing::Climb { grab, rise, .. }) = self.pack.tasks.get(i).map(|t| &t.does) else { return vec![] };
        let most = self.start_height().min(self.ceiling()) - 0.03;
        let mut out = vec![];
        for band in grab {
            let base = 0.06;
            // it has to get above what it holds; no taller than it needs to be
            let top = (band[1] + 0.03).min(self.ceiling() - 0.05);
            if top < band[0] + 0.03 { continue; }
            // sliding tubes: half of its reach is travel, so at least half of it is the tube
            let long = ((top - base) / 2.0 + 0.02).max(top - base - (rise + 0.2).max(0.45)).min(most - base);
            let travel = top - base - long;
            if travel < rise + 0.03 { continue; }
            let mut k = Maker::new(self, lib, r);
            let mut t = Template::hook_default();
            t.mount.offset = [r.frame.length / 2.0 - 0.14, 0.0, base];
            if let Params::Hook { travel: d, length, .. } = &mut t.params { *d = travel; *length = long; }
            // the climber that's there, made to fit, or a new one
            let old = r.mechanisms.iter().find(|m| m.kind == MechKind::Hook && m.template.is_some());
            let id = match old {
                Some(m) => { if templates::rebuild(&mut k.r, m.id, t).is_err() { continue; } k.parts.push(m.id); k.r.controls.presets.retain(|p| !matches!(p.name.as_str(), "Hook up" | "Climb")); Some(m.id) }
                None => k.add(t),
            };
            let Some(id) = id else { continue };
            let left: Vec<Id> = k.r.controls.presets.iter().map(|p| p.id).collect();
            k.r.controls.bindings.retain(|b| !matches!(b.action, Action::Preset { preset } if !left.contains(&preset)));
            let Some(link) = k.r.mechanism(id).and_then(|m| m.links.last().copied()) else { continue };
            let c = Chain::new(&k.r, link);
            let Some((j, _, _)) = c.driven.first().copied() else { continue };
            for (name, v, b) in [("Hook up", travel, Button::Start), ("Climb", 0.0, Button::Back)] {
                k.position(link, name, &Values::from([(j, v)]));
                // out of the way of the ones used all match
                if k.r.controls.bindings.iter().any(|x| x.button == b) { continue; }
                let Some(id) = k.r.controls.presets.iter().find(|p| p.name == name).map(|p| p.id) else { continue };
                match k.r.controls.bindings.iter_mut().find(|x| matches!(x.action, Action::Preset { preset } if preset == id)) { Some(x) => x.button = b, None => k.r.controls.bindings.push(Binding { button: b, action: Action::Preset { preset: id } }) }
            }
            k.why.push(format!("Its hook goes up to {} and comes down on it. Then the winch lifts the robot {}.", inches(top), inches(travel - 0.03)));
            k.why.push(format!("25:1 on a 1 in. spool pulls the robot's {:.0} lb several times over.", k.r.driven_mass() / library::LB));
            let name = old.map_or("Telescoping hook".to_string(), |m| format!("Refit your {}", m.name));
            out.extend(k.done(&name, need));
            if !out.is_empty() { break; }
        }
        out
    }
}

/// Half a claw's thickness, folded up or not.
fn claw_half(lib: &Library, t: &Template) -> f64 { match &t.params { Params::Claw { gap, wheel, .. } => gap / 2.0 + 2.0 * wheel_radius(lib, wheel) + 0.005, _ => 0.1 } }
fn depth(t: &Template) -> f64 { match t.params { Params::Claw { depth, .. } => depth, _ => 0.1 } }
/// how far out a claw holds its piece
fn holds(t: &Template) -> f64 {
    let mut r = Robot::new("claw");
    templates::add(&mut r, t.clone()).ok().and_then(|id| Some(r.mechanism(id)?.holders.first()?.pose.pos[0])).unwrap_or(depth(t) / 2.0) - t.mount.offset[0]
}

impl Maker<'_> {
    /// A wrist that starts folded up.
    fn wrist(&mut self, on: Option<Id>, offset: V3, long: f64) -> Option<Id> {
        let mut t = Template::wrist_default();
        if let Params::Wrist { length, min_deg, max_deg, start_deg, .. } = &mut t.params { *length = long; *min_deg = -80.0; *max_deg = 100.0; *start_deg = 90.0; }
        t.mount = Mount { on, offset, rotation_deg: [0.0; 3] };
        self.add(t)
    }
}
