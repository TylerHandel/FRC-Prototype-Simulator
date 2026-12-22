//! Game packs (PLAN.md D11): the field's static shapes, where pieces start, feeders, scoring zones,
//! points and match timing, as data in `assets/games/<id>/game.json`.
use model::math::*;
use model::V3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GamePack {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub about: String,
    pub field: FieldSize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot_size: Option<RobotSize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub design_reference: Option<DesignReference>,
    pub statics: Vec<Static>,
    #[serde(default)]
    pub pieces: Vec<Spawn>,
    #[serde(default)]
    pub feeders: Vec<Feeder>,
    #[serde(default)]
    pub zones: Vec<Zone>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reef_faces: Vec<ReefFace>,
    /// what game.json says that the app doesn't know, by where it is (a misspelt or misplaced key)
    #[serde(skip)]
    pub unknown: Vec<String>,
    /// what the robot itself does for points: leave, park, climb
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tasks: Vec<RobotTask>,
    /// the most of a piece a robot may hold at once
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limits: Vec<PieceLimit>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ranking: Vec<Ranking>,
    pub timing: Timing,
    pub start: Start,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub practice_start: Option<Start>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FieldSize { pub length: f64, pub width: f64, pub carpet_friction: f64 }

/// Outline coordinates in metres from the aligned front bumper, at carpet height.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DesignReference {
    pub name: String,
    pub side: OutlineView,
    pub top: OutlineView,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OutlineView {
    /// Closed contours in forward/up (side) or forward/left (top) coordinates.
    pub contours: Vec<Vec<[f32; 2]>>,
    #[serde(default)]
    pub labels: Vec<OutlineLabel>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OutlineLabel {
    pub text: String,
    pub at: [f32; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip: Option<[f32; 2]>,
}

/// Nominal geometry checks for a rectangular chassis. All distances are in metres.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotSize {
    pub perimeter: f64,
    pub start_height: f64,
    pub start_extension: f64,
    pub extension: f64,
    #[serde(default)]
    pub operating_height: Option<f64>,
    #[serde(default)]
    pub one_side: bool,
    /// the most a robot may weigh at inspection, kg: without bumpers and battery, and without only
    /// the battery
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub weight: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub weight_with_bumpers: Option<f64>,
    #[serde(default)]
    pub source: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Static {
    pub name: String,
    pub shape: StaticShape,
    pub pos: V3,
    #[serde(default)]
    pub euler_deg: V3,
    #[serde(default)]
    pub color: String,
    /// a hollow piece slides over it (a REEF branch)
    #[serde(default)]
    pub bore: bool,
    /// drawn but not solid (lines, marks)
    #[serde(default)]
    pub ghost: bool,
    /// also make the other alliance's copy, turned half round the field's centre
    #[serde(default, skip_serializing_if = "is_false")]
    pub mirror: bool,
    /// the copy's colour (else the same)
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub mirror_color: String,
}

fn is_false(b: &bool) -> bool { !*b }

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StaticShape { Box { size: V3 }, Cylinder { radius: f64, length: f64 } }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Spawn {
    pub piece: String,
    pub pos: V3,
    /// turn about the vertical, deg; and whether it stands on end (a tube)
    #[serde(default)]
    pub yaw_deg: f64,
    #[serde(default)]
    pub upright: bool,
    /// a block of pieces: this many along x and y, `spacing` apart (m), `pos` the first's place
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grid: Option<[u32; 2]>,
    #[serde(default)]
    pub spacing: [f64; 2],
    #[serde(default, skip_serializing_if = "is_false")]
    pub mirror: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Feeder {
    pub name: String,
    pub piece: String,
    pub alliance: String,
    /// where it drops a piece and which way it sends it
    pub pos: V3,
    pub dir: V3,
    pub speed: f64,
    /// the soonest it gives another, s
    pub interval: f64,
    /// how far a robot has to be for it to give one, m
    pub reach: f64,
    /// how many pieces it holds to start (pieces that leave the field come back to it)
    #[serde(default = "two")]
    pub stock: u32,
    #[serde(default, skip_serializing_if = "is_false")]
    pub mirror: bool,
}

fn two() -> u32 { 2 }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Zone {
    pub name: String,
    pub alliance: String,
    pub piece: String,
    pub center: V3,
    pub size: V3,
    #[serde(default)]
    pub euler_deg: V3,
    /// A regular prism instead of a box (a HUB's hexagonal opening): this many sides, a corner on
    /// its own x axis, size[1] across its flats and size[2] tall (size[0] is just for show).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sides: Option<u32>,
    pub auto_points: f64,
    pub teleop_points: f64,
    /// how many pieces it can count
    #[serde(default = "one")]
    pub capacity: u32,
    /// where a piece released close enough is seated (Concept's scoring assist), and how close
    #[serde(default)]
    pub seat: Option<Seat>,
    /// A receptacle that must physically support the piece before it counts.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub support: Option<String>,
    /// a goal that gives scored pieces back (a HUB): each is counted, then sent out from here
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exit: Option<Exit>,
    /// a goal that only counts some of the time; None: always
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active: Option<Active>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub mirror: bool,
}

/// When a goal counts: in the `always` phases, and in every other one of the `turns`. The alliance
/// that scored more in AUTO sits the first turn out (REBUILT's HUBS). "AUTO" is a phase too.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Active {
    #[serde(default)]
    pub always: Vec<String>,
    #[serde(default)]
    pub turns: Vec<String>,
}

/// Something the robot does for points, once.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotTask {
    pub name: String,
    pub alliance: String,
    pub does: Doing,
    /// for having done it when AUTO ends, and when the match does
    #[serde(default)]
    pub auto_points: f64,
    #[serde(default)]
    pub points: f64,
    /// only the best of a group's tasks counts (PARK or a CAGE, one TOWER LEVEL)
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub group: String,
    #[serde(default, skip_serializing_if = "is_false")]
    pub mirror: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Doing {
    /// the bumpers are clear of an area (the starting line): its middle and its size, m
    Leave { center: [f64; 2], size: [f64; 2] },
    /// the bumpers are at least partly in an area
    Park { center: [f64; 2], size: [f64; 2] },
    /// A climber takes hold of something at one of `at`, within `reach` of it, with its tip at one
    /// of the `grab` heights (low and high, m), then pulls the robot up by `rise`.
    Climb { at: Vec<[f64; 2]>, reach: [f64; 2], grab: Vec<[f64; 2]>, rise: f64 },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PieceLimit { pub piece: String, pub held: u32 }

/// A ranking point: one of these reached (`at_least`) by every kind of goal in `each`, by all the
/// goals in `total` together, or by the points of a group of tasks.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Ranking {
    pub name: String,
    pub at_least: f64,
    /// goals by the start of their names, less the alliance ("L1"): each needs that many
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub each: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub total: Vec<String>,
    /// a task group whose points count
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub task_points: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub note: String,
}

/// Where a goal sends its pieces back out: from `pos`, along `dir`, at `speed` m/s.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Exit { pub pos: V3, pub dir: V3, pub speed: f64 }

fn one() -> u32 { 1 }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Seat {
    pub pos: V3, pub euler_deg: V3, pub tolerance: f64,
    #[serde(default)] pub peg_tip: Option<V3>,
    #[serde(default)] pub peg_radius: f64,
}

impl Seat {
    /// Require a length of branch inside the bore. A pipe balanced beside the tip can be
    /// equally close to the seat's centre, including when it is perpendicular to the branch.
    pub fn threaded(&self, pipe: Pose, inner_radius: f64, half: f64) -> bool {
        let Some(tip) = self.peg_tip else { return true };
        let local = pipe.inverse();
        let start = local.apply(tip);
        let axis = local.rotate(qrot(euler_to_quat(self.euler_deg.map(f64::to_radians)), [0., 0., 1.]));
        if axis[2].abs() < 0.80 { return false; }
        let clearance = inner_radius - self.peg_radius + 0.002;
        let mut consecutive = 0;
        for i in 0..=10 {
            let p = sub(start, scale(axis, f64::from(i) * 0.018));
            if p[2].abs() < half && p[0].hypot(p[1]) <= clearance {
                consecutive += 1;
                if consecutive >= 3 { return true; }
            } else { consecutive = 0; }
        }
        false
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ReefFace { pub center: [f64; 2], pub yaw_deg: f64, pub branch_offset: f64 }

impl ReefFace {
    pub fn normal(self) -> V3 {
        let a = self.yaw_deg.to_radians();
        [a.cos(), a.sin(), 0.]
    }
    /// A branch's centreline on the chosen side of the view and the robot yaw needed to approach it.
    /// A view yaw of zero looks away from the blue driver station along field +X.
    pub fn branch(self, view_yaw: f64, right: bool) -> (V3, f64) {
        let n = self.normal();
        let tangent = [-n[1], n[0], 0.];
        let camera_right = [view_yaw.sin(), -view_yaw.cos(), 0.];
        let sign = if dot(camera_right, tangent) < -1e-8 { -1. } else { 1. };
        let offset = self.branch_offset * if right { sign } else { -sign };
        (add([self.center[0], self.center[1], 0.], scale(tangent, offset)), (-n[1]).atan2(-n[0]))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Timing {
    pub auto: f64,
    pub teleop: f64,
    /// between AUTO and TELEOP, robots off, s
    #[serde(default, skip_serializing_if = "is_zero")]
    pub pause: f64,
    /// how long pieces still count after AUTO, after a goal's turn, and after TELEOP, s. Tasks at
    /// the end of the match are judged then too.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub grace: f64,
    /// TELEOP's parts, in order; none: all one
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub phases: Vec<Phase>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Phase { pub name: String, pub seconds: f64 }

fn is_zero(x: &f64) -> bool { *x == 0.0 }

pub const AUTO: &str = "AUTO";
pub const PAUSE: &str = "Pause";
pub const TELEOP: &str = "TELEOP";
pub const OVER: &str = "Over";

impl Timing {
    pub fn teleop_starts(&self) -> f64 { self.auto + self.pause }
    pub fn ends(&self) -> f64 { self.teleop_starts() + self.teleop }
    /// when the last points are judged
    pub fn judged(&self) -> f64 { self.ends() + self.grace }
    /// the phase at a time from the match's start, and the seconds left of it
    pub fn at(&self, t: f64) -> (&str, f64) {
        if t < self.auto { return (AUTO, self.auto - t); }
        let mut end = self.teleop_starts();
        if t < end { return (PAUSE, end - t); }
        for p in &self.phases {
            end += p.seconds;
            if t < end { return (&p.name, end - t); }
        }
        if t < self.ends() { (TELEOP, self.ends() - t) } else { (OVER, 0.0) }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Start { pub pos: [f64; 2], pub yaw_deg: f64 }

impl Zone {
    /// Its name without its alliance: "Blue L2 1l" is "L2 1l".
    pub fn plain_name(&self) -> String { plain(&self.name) }

    /// Whether a piece reaching it at `t` counts. `out_first`: this goal's alliance sits out the first turn.
    pub fn counts(&self, timing: &Timing, t: f64, out_first: bool) -> bool {
        if t >= timing.judged() { return false; }
        let Some(a) = &self.active else { return true };
        let on = |t: f64| {
            let phase = timing.at(t).0;
            a.always.iter().any(|p| p == phase) || a.turns.iter().position(|p| p == phase).is_some_and(|i| (i % 2 == 1) == out_first)
        };
        on(t) || on((t - timing.grace).max(0.0))
    }
    pub fn contains(&self, p: V3) -> bool {
        let q = qconj(euler_to_quat(self.euler_deg.map(f64::to_radians)));
        let l = qrot(q, sub(p, self.center));
        match self.sides {
            Some(n) if n >= 3 => {
                // inside every flat: their normals sit half a side's turn off the corners
                let step = std::f64::consts::TAU / n as f64;
                l[2].abs() <= self.size[2] / 2.0 && (0..n).all(|k| {
                    let a = step * (k as f64 + 0.5);
                    l[0] * a.cos() + l[1] * a.sin() <= self.size[1] / 2.0
                })
            }
            _ => (0..3).all(|i| l[i].abs() <= self.size[i] / 2.0),
        }
    }
}

/// A name without its alliance.
pub fn plain(name: &str) -> String { name.split_whitespace().filter(|w| !matches!(w.to_lowercase().as_str(), "blue" | "red" | "(red)")).collect::<Vec<_>>().join(" ") }

/// "Blue" for "Red" and the other way round; "(red)" added when the name says neither.
fn other_side(s: &str) -> String {
    if s.contains("Blue") { s.replace("Blue", "Red") } else if s.contains("Red") { s.replace("Red", "Blue") }
    else if s.contains("blue") { s.replace("blue", "red") } else if s.contains("red") { s.replace("red", "blue") }
    else if s.is_empty() { s.into() } else { format!("{s} (red)") }
}

/// The packs that come with the app: (id, game.json)
const BUILTIN: [(&str, &str); 2] = [
    ("reefscape-2025", include_str!("../../../assets/games/reefscape-2025/game.json")),
    ("rebuilt-2026", include_str!("../../../assets/games/rebuilt-2026/game.json")),
];

/// A game pack and where it came from: the app (no folder) or a folder of the user's, which may
/// also hold the game's own pieces (`pieces.json`, the library's format).
#[derive(Debug, Clone)]
pub struct Found { pub pack: GamePack, pub dir: Option<std::path::PathBuf> }

impl GamePack {
    pub fn builtin(id: &str) -> Option<GamePack> {
        let s = BUILTIN.iter().find(|b| b.0 == id)?.1;
        GamePack::parse(s).map_err(|e| eprintln!("game pack {id}: {e}")).ok()
    }
    /// From game.json's text, with where it went wrong in words a person can act on.
    pub fn parse(s: &str) -> Result<GamePack, String> {
        let mut unknown = vec![];
        let mut g: GamePack = serde_ignored::deserialize(&mut serde_json::Deserializer::from_str(s), |path| unknown.push(path.to_string().replace(".?", "")))
            .map_err(|e| format!("game.json line {}, column {}: {}", e.line(), e.column(), e))?;
        g.unknown = unknown;
        if let Some(s) = &g.robot_size {
            if s.perimeter <= 0.0 || s.start_height <= 0.0 || s.operating_height.is_some_and(|h| h <= 0.0)
                || s.start_extension < 0.0 || s.extension < 0.0 || s.weight.is_some_and(|w| w <= 0.0) || s.weight_with_bumpers.is_some_and(|w| w <= 0.0) {
                return Err("robot_size needs positive height, perimeter and weight limits and nonnegative extension limits.".into());
            }
            if !s.source.is_empty() && !s.source.starts_with("https://") { return Err("Use an HTTPS link for robot_size.source, or omit it.".into()); }
        }
        g.expand();
        Ok(g)
    }

    /// Makes what the pack asks to be made: blocks of pieces from `grid`, and the other alliance's
    /// copy of everything marked `mirror` (turned half round the field's centre, Blue named Red).
    pub fn expand(&mut self) {
        let mut spawns = vec![];
        for p in self.pieces.drain(..) {
            let [nx, ny] = p.grid.unwrap_or([1, 1]);
            for i in 0..nx.max(1) { for j in 0..ny.max(1) {
                spawns.push(Spawn { pos: [p.pos[0] + i as f64 * p.spacing[0], p.pos[1] + j as f64 * p.spacing[1], p.pos[2]], grid: None, ..p.clone() });
            } }
        }
        let turn = |v: V3| [-v[0], -v[1], v[2]];
        let yaw = |e: V3| [e[0], e[1], e[2] + 180.0];
        let mut extra = vec![];
        for p in spawns.iter().filter(|p| p.mirror) { extra.push(Spawn { pos: turn(p.pos), yaw_deg: p.yaw_deg + 180.0, mirror: false, ..p.clone() }); }
        spawns.extend(extra);
        self.pieces = spawns;
        let statics: Vec<Static> = self.statics.iter().filter(|x| x.mirror).map(|x| Static {
            name: other_side(&x.name), pos: turn(x.pos), euler_deg: yaw(x.euler_deg), mirror: false,
            color: if x.mirror_color.is_empty() { x.color.clone() } else { x.mirror_color.clone() }, mirror_color: String::new(), ..x.clone()
        }).collect();
        self.statics.extend(statics);
        let feeders: Vec<Feeder> = self.feeders.iter().filter(|x| x.mirror).map(|x| Feeder {
            name: other_side(&x.name), alliance: other_side(&x.alliance), pos: turn(x.pos), dir: turn(x.dir), mirror: false, ..x.clone()
        }).collect();
        self.feeders.extend(feeders);
        let zones: Vec<Zone> = self.zones.iter().filter(|x| x.mirror).map(|x| Zone {
            name: other_side(&x.name), alliance: other_side(&x.alliance), center: turn(x.center), euler_deg: yaw(x.euler_deg), mirror: false,
            seat: x.seat.as_ref().map(|s| Seat { pos: turn(s.pos), euler_deg: yaw(s.euler_deg), peg_tip: s.peg_tip.map(turn), ..s.clone() }),
            support: x.support.as_deref().map(other_side),
            exit: x.exit.as_ref().map(|e| Exit { pos: turn(e.pos), dir: turn(e.dir), speed: e.speed }),
            ..x.clone()
        }).collect();
        self.zones.extend(zones);
        let flip = |p: [f64; 2]| [-p[0], -p[1]];
        let tasks: Vec<RobotTask> = self.tasks.iter().filter(|x| x.mirror).map(|x| RobotTask {
            name: other_side(&x.name), alliance: other_side(&x.alliance), mirror: false,
            does: match x.does.clone() {
                Doing::Leave { center, size } => Doing::Leave { center: flip(center), size },
                Doing::Park { center, size } => Doing::Park { center: flip(center), size },
                Doing::Climb { at, reach, grab, rise } => Doing::Climb { at: at.into_iter().map(flip).collect(), reach, grab, rise },
            },
            ..x.clone()
        }).collect();
        self.tasks.extend(tasks);
        for x in &mut self.tasks { x.mirror = false; }
        for x in &mut self.statics { x.mirror = false; }
        for x in &mut self.feeders { x.mirror = false; }
        for x in &mut self.zones { x.mirror = false; }
        for x in &mut self.pieces { x.mirror = false; }
    }
    pub fn load(dir: &std::path::Path) -> Result<GamePack, String> {
        let s = std::fs::read_to_string(dir.join("game.json")).map_err(|e| format!("{}: {e}", dir.join("game.json").display()))?;
        GamePack::parse(&s)
    }
    /// The alliance the robot plays for: the one whose side it starts on.
    pub fn own(&self) -> &'static str { if self.start.pos[0] <= 0.0 { "blue" } else { "red" } }
    pub fn ids() -> Vec<&'static str> { BUILTIN.iter().map(|b| b.0).collect() }

    /// Things in the pack that will go wrong or surprise, each a sentence saying what and where.
    /// `lib` must already hold the pack's own pieces.
    pub fn check(&self, lib: &library::Library) -> Vec<String> {
        let mut out: Vec<String> = self.unknown.iter().filter(|u| !u.split('.').any(|k| k.starts_with('_'))).map(|u| format!("{u}: the app doesn't know this, so it does nothing. Check its spelling and where it is (counting from 0)")).collect();
        let (hx, hy) = (self.field.length / 2.0, self.field.width / 2.0);
        let off = |p: V3| p[0].abs() > hx + 1.5 || p[1].abs() > hy + 1.5;
        let piece = |id: &str, what: &str, out: &mut Vec<String>| if lib.piece(id).is_none() { out.push(format!("{what}: no game piece '{id}' (add it to the pack's pieces.json, or use one in the library)")); };
        if self.field.length <= 0.0 || self.field.width <= 0.0 { out.push("field: length and width must be more than 0".into()); }
        for s in &self.statics {
            let bad = match &s.shape { StaticShape::Box { size } => size.iter().any(|x| *x <= 0.0), StaticShape::Cylinder { radius, length } => *radius <= 0.0 || *length <= 0.0 };
            if bad { out.push(format!("'{}': every size must be more than 0", s.name)); }
            if off(s.pos) { out.push(format!("'{}' is off the field, at {:?}", s.name, s.pos)); }
        }
        for (i, p) in self.pieces.iter().enumerate() {
            piece(&p.piece, &format!("pieces[{i}]"), &mut out);
            if off(p.pos) { out.push(format!("pieces[{i}] ({}) is off the field", p.piece)); }
        }
        for f in &self.feeders {
            piece(&f.piece, &format!("feeder '{}'", f.name), &mut out);
            if len(f.dir) < 1e-6 { out.push(format!("feeder '{}': dir can't be 0, 0, 0", f.name)); }
            if f.interval <= 0.0 || f.reach <= 0.0 { out.push(format!("feeder '{}': interval and reach must be more than 0", f.name)); }
        }
        let mut names = std::collections::HashSet::new();
        for z in &self.zones {
            piece(&z.piece, &format!("zone '{}'", z.name), &mut out);
            if z.size.iter().any(|x| *x <= 0.0) { out.push(format!("zone '{}': every size must be more than 0", z.name)); }
            if z.capacity == 0 { out.push(format!("zone '{}': capacity 0 can never score", z.name)); }
            if z.seat.as_ref().is_some_and(|s| s.tolerance <= 0.0) { out.push(format!("zone '{}': the seat's tolerance must be more than 0", z.name)); }
            if !names.insert(z.name.clone()) { out.push(format!("zone '{}' is named twice: the cycle log won't tell them apart", z.name)); }
            if off(z.center) { out.push(format!("zone '{}' is off the field", z.name)); }
        }
        if self.zones.is_empty() { out.push("no scoring zones: nothing will score".into()); }
        if self.start.pos[0].abs() > hx || self.start.pos[1].abs() > hy { out.push("start: the robot starts off the field".into()); }
        let phases: f64 = self.timing.phases.iter().map(|p| p.seconds).sum();
        if !self.timing.phases.is_empty() && (phases - self.timing.teleop).abs() > 0.01 { out.push(format!("timing: teleop is {} s, but its phases add up to {phases} s", self.timing.teleop)); }
        if self.timing.pause < 0.0 || self.timing.grace < 0.0 { out.push("timing: pause and grace can't be negative".into()); }
        let known = |p: &String| p == AUTO || p == TELEOP || self.timing.phases.iter().any(|x| x.name == *p);
        for z in &self.zones {
            for p in z.active.iter().flat_map(|a| a.always.iter().chain(&a.turns)).filter(|p| !known(p)) { out.push(format!("zone '{}': there's no phase called '{p}' in timing", z.name)); }
        }
        for t in &self.tasks {
            let bad = match &t.does {
                Doing::Leave { size, .. } | Doing::Park { size, .. } => size.iter().any(|x| *x <= 0.0),
                Doing::Climb { at, reach, grab, rise } => at.is_empty() || grab.is_empty() || *rise <= 0.0 || reach.iter().any(|x| *x <= 0.0) || grab.iter().any(|g| g[1] <= g[0]),
            };
            if bad { out.push(format!("task '{}': sizes, reach and rise must be more than 0, and each grab goes from low to high", t.name)); }
            if t.points == 0.0 && t.auto_points == 0.0 { out.push(format!("task '{}': it's worth no points", t.name)); }
            if t.alliance.is_empty() { out.push(format!("task '{}': say which alliance's it is", t.name)); }
        }
        for l in &self.limits { piece(&l.piece, "limits", &mut out); }
        for r in &self.ranking {
            for g in r.each.iter().chain(&r.total).filter(|g| !self.zones.iter().any(|z| z.plain_name().starts_with(g.as_str()))) { out.push(format!("ranking '{}': no goal's name starts with '{g}'", r.name)); }
            if !r.task_points.is_empty() && !self.tasks.iter().any(|t| t.group == r.task_points) { out.push(format!("ranking '{}': no task is in the group '{}'", r.name, r.task_points)); }
        }
        if self.timing.auto < 0.0 || self.timing.teleop <= 0.0 { out.push("timing: auto can't be negative and teleop must be more than 0".into()); }
        out
    }
}

/// The pack named `id`: one that comes with the app, else a folder under one of `dirs` whose
/// game.json has that id.
pub fn find(id: &str, dirs: &[std::path::PathBuf]) -> Result<Found, String> {
    for (pid, dir, r) in list(dirs) {
        if pid == id { return r.map(|pack| Found { pack, dir }); }
    }
    Err(format!("no game pack '{id}': put its folder in {}", dirs.first().map_or("the game packs folder".into(), |d| d.display().to_string())))
}

/// Every pack the app can see: (id, folder, the pack or what's wrong with it). Folders whose
/// game.json won't read are listed by folder name with the reason.
pub fn list(dirs: &[std::path::PathBuf]) -> Vec<(String, Option<std::path::PathBuf>, Result<GamePack, String>)> {
    let mut out: Vec<(String, Option<std::path::PathBuf>, Result<GamePack, String>)> = BUILTIN.iter().map(|b| (b.0.to_string(), None, GamePack::parse(b.1))).collect();
    for d in dirs {
        let Ok(rd) = std::fs::read_dir(d) else { continue };
        let mut folders: Vec<std::path::PathBuf> = rd.filter_map(|e| e.ok()).map(|e| e.path()).filter(|p| p.join("game.json").is_file()).collect();
        folders.sort();
        for f in folders {
            let r = GamePack::load(&f);
            let id = r.as_ref().map(|g| g.id.clone()).unwrap_or_else(|_| f.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default());
            // a folder of the user's with the same id as a built-in one replaces it
            out.retain(|x| x.0 != id);
            out.push((id, Some(f), r));
        }
    }
    out
}

/// The match: phase, clock, points and what each scoring zone holds.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Match {
    pub running: bool,
    pub time: f64,
    pub score: f64,
    pub filled: Vec<u32>,
    pub log: Vec<Event>,
    /// points for pieces that arrived as AUTO's, which settle whose goal sits out first
    #[serde(default)]
    pub auto_piece_points: f64,
    /// tasks judged so far, by name (without the alliance), with what each earned
    #[serde(default)]
    pub tasks: Vec<(String, f64)>,
    #[serde(default)]
    pub record: Record,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Event {
    pub time: f64,
    pub what: String,
    pub points: f64,
    /// the goal or the task it was, without the alliance (nothing for a pickup)
    #[serde(default)]
    pub source: String,
}

/// What the match card needs that isn't in the log.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Record {
    /// s standing at a human player with room for a piece, and s holding nothing at all
    pub waiting: f64,
    pub empty: f64,
    /// taken from the battery, J, and its lowest voltage
    pub energy: f64,
    pub lowest_voltage: f64,
    pub brownout: f64,
    /// pieces that got to a goal that wasn't counting
    pub wasted: u32,
    /// each rule broken: what, how long for, s, and when it was first
    pub broken: Vec<(String, f64, f64)>,
}

impl Record {
    pub(crate) fn breaks(&mut self, what: String, dt: f64, at: f64) {
        match self.broken.iter_mut().find(|b| b.0 == what) { Some(b) => b.1 += dt, None => self.broken.push((what, dt, at)) }
    }
}

impl Match {
    pub fn phase<'a>(&self, t: &'a Timing) -> &'a str { if self.running { t.at(self.time).0 } else { "Practice" } }
    /// seconds left of AUTO, or of the match
    pub fn remaining(&self, t: &Timing) -> f64 {
        if self.time < t.auto { t.auto - self.time } else { (t.ends() - self.time).clamp(0.0, t.teleop) }
    }
    /// Whether this alliance's goal sits out the first turn. With one robot there's no other score
    /// to compare, so scoring at all in AUTO is scoring more.
    pub fn out_first(&self, alliance: &str, own: &str) -> bool { (alliance == own) == (self.auto_piece_points > 0.0) }
}

/// What a match came to, for the card at the buzzer.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Card {
    pub score: f64,
    /// each goal and task: its name, how many, and their points
    pub sources: Vec<(String, u32, f64)>,
    /// each kind of goal: its name, how many cycles, the middle time and the spread (the 25th to the 75th percentile), s
    pub cycles: Vec<(String, u32, f64, [f64; 2])>,
    pub ranking: Vec<RankingResult>,
    pub record: Record,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RankingResult { pub name: String, pub got: String, pub earned: bool, pub note: String }

/// Goals of a kind share the start of their names: "L2 1l" and "L2 3r" are L2. As few words as
/// tell them from the other goals.
pub fn goal_kind(zones: &[Zone], plain_name: &str) -> String {
    let Some(z) = zones.iter().find(|z| z.plain_name() == plain_name) else { return plain_name.into() };
    let words: Vec<&str> = plain_name.split_whitespace().collect();
    let mut keep = words.len();
    let kin = |o: &Zone| o.piece == z.piece && o.teleop_points == z.teleop_points && o.auto_points == z.auto_points && (o.center[2] - z.center[2]).abs() < 0.05;
    for other in zones.iter().filter(|o| kin(o)) {
        let name = other.plain_name();
        let same = name.split_whitespace().zip(&words).take_while(|(a, b)| a == *b).count();
        if same > 0 { keep = keep.min(same); }
    }
    let clash = |n: usize| zones.iter().filter(|o| !kin(o)).any(|o| { let name = o.plain_name(); let w: Vec<&str> = name.split_whitespace().collect(); w.len() >= n && w[..n] == words[..n] });
    let keep = if zones.iter().filter(|o| kin(o) && o.alliance == z.alliance).count() > 1 { (1..keep).find(|n| !clash(*n)).unwrap_or(keep) } else { keep };
    words[..keep].join(" ")
}

impl Card {
    pub fn of(m: &Match, g: &GamePack) -> Card {
        let mut c = Card { score: m.score, record: m.record.clone(), ..Default::default() };
        let kind = |e: &Event| goal_kind(&g.zones, &e.source);
        let mut times: Vec<(String, Vec<f64>)> = vec![];
        let mut last = 0.0;
        for e in m.log.iter().filter(|e| !e.source.is_empty() && e.points != 0.0) {
            let k = kind(e);
            match c.sources.iter_mut().find(|s| s.0 == k) { Some(s) => { s.1 += 1; s.2 += e.points; } None => c.sources.push((k.clone(), 1, e.points)) }
            if g.zones.iter().any(|z| z.plain_name() == e.source) {
                // a volley from a hopper is one cycle: what came within a second of the last one
                if last == 0.0 || e.time - last > 1.0 {
                    match times.iter_mut().find(|t| t.0 == k) { Some(t) => t.1.push(e.time - last), None => times.push((k, vec![e.time - last])) }
                }
                last = e.time;
            }
        }
        c.sources.sort_by(|a, b| b.2.total_cmp(&a.2));
        c.cycles = times.into_iter().map(|(k, mut v)| {
            v.sort_by(f64::total_cmp);
            let q = |f: f64| { let x = f * (v.len() - 1) as f64; let (i, r) = (x as usize, x.fract()); v[i] + r * (v[(i + 1).min(v.len() - 1)] - v[i]) };
            (k, v.len() as u32, q(0.5), [q(0.25), q(0.75)])
        }).collect();
        let count = |start: &str| m.log.iter().filter(|e| e.points > 0.0 && !e.source.is_empty() && e.source.split_whitespace().next() == start.split_whitespace().next() && e.source.starts_with(start)).count() as f64;
        c.ranking = g.ranking.iter().map(|r| {
            let parts: Vec<(String, f64)> = if !r.each.is_empty() { r.each.iter().map(|e| (e.clone(), count(e))).collect() }
                else if !r.total.is_empty() { vec![(r.total.join(" and "), r.total.iter().map(|e| count(e)).sum())] }
                else { vec![(format!("{} points", r.task_points), m.tasks.iter().filter(|t| g.tasks.iter().any(|x| x.group == r.task_points && plain(&x.name) == t.0)).map(|t| t.1).fold(0.0, |a, b| a + b))] };
            RankingResult { name: r.name.clone(), earned: parts.iter().all(|p| p.1 >= r.at_least), note: r.note.clone(),
                got: parts.iter().map(|(n, x)| format!("{n} {x:.0} of {:.0}", r.at_least)).collect::<Vec<_>>().join(", ") }
        }).collect();
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dir(name: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("fps-games-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn a_hexagonal_zone_holds_points_inside_its_flats() {
        let z = Zone { name: "hex".into(), alliance: String::new(), piece: String::new(), center: [1.0, 2.0, 1.6], size: [1.2230, 1.0592, 0.35], euler_deg: [0.0; 3],
            sides: Some(6), auto_points: 1.0, teleop_points: 1.0, capacity: 1, seat: None, support: None, exit: None, active: None, mirror: false };
        let at = |x: f64, y: f64, h: f64| z.contains([1.0 + x, 2.0 + y, 1.6 + h]);
        assert!(at(0.0, 0.0, 0.0));
        assert!(at(0.6, 0.0, 0.0), "out to a corner along x");
        assert!(at(0.0, 0.52, 0.0) && !at(0.0, 0.54, 0.0), "a flat faces y, 0.5296 out");
        assert!(at(0.30, 0.52, 0.0) && !at(0.32, 0.52, 0.0), "the corner at 60 degrees");
        assert!(!at(0.5, 0.5, 0.0), "the square's corner is outside");
        assert!(!at(0.0, 0.0, 0.2), "above it");
        let square = Zone { sides: None, ..z.clone() };
        assert!(square.contains([1.5, 2.5, 1.6]) && !square.contains([1.7, 2.0, 1.6]));
    }

    #[test]
    fn a_key_in_the_wrong_place_is_pointed_out() {
        let s = r#"{ "id": "t", "name": "T", "field": { "length": 16, "width": 8, "carpet_friction": 1.0 }, "_note": "ours",
            "statics": [ { "name": "Goal", "shape": { "box": { "size": [1, 1, 1] } }, "pos": [0, 0, 0.5], "active": { "always": ["AUTO"] } } ],
            "timing": { "auto": 15, "teleop": 135, "phases": [ { "name": "SHIFT", "seconds": 100 } ] }, "start": { "pos": [-6, 0], "yaw_deg": 0 } }"#;
        let c = GamePack::parse(s).unwrap().check(&library::Library::builtin());
        assert!(c.iter().any(|x| x.starts_with("statics.0.active: the app doesn't know this")), "{c:?}");
        assert!(c.iter().any(|x| x.contains("phases add up to 100")), "{c:?}");
        assert!(!c.iter().any(|x| x.contains("_note")), "notes to yourself are fine: {c:?}");
    }

    #[test]
    fn the_built_in_packs_read_and_have_nothing_to_fix() {
        let lib = library::Library::builtin();
        for id in GamePack::ids() {
            let g = GamePack::builtin(id).unwrap_or_else(|| panic!("{id} doesn't read"));
            assert!(g.check(&lib).is_empty(), "{id}: {:?}", g.check(&lib));
        }
    }

    #[test]
    fn a_pack_from_a_folder_with_its_own_piece() {
        let root = dir("own");
        let pack = root.join("my-game");
        std::fs::create_dir_all(&pack).unwrap();
        std::fs::write(pack.join("pieces.json"), r##"{ "pieces": [ { "id": "widget-2027", "name": "WIDGET", "game": "2027", "shape": { "sphere": { "d_in": 7.0 } }, "mass_kg": 0.3, "surface": "foam", "law": "rigid", "color": "#ff8800", "source": "test", "measured": false } ] }"##).unwrap();
        std::fs::write(pack.join("game.json"), r#"{ "id": "my-game", "name": "My game", "field": { "length": 16, "width": 8, "carpet_friction": 1.0 },
            "statics": [ { "name": "Goal", "shape": { "box": { "size": [1, 1, 1] } }, "pos": [3, 0, 0.5] } ],
            "pieces": [ { "piece": "widget-2027", "pos": [1, 0, 0.1] } ],
            "zones": [ { "name": "Goal", "alliance": "blue", "piece": "widget-2027", "center": [3, 0, 1.2], "size": [1, 1, 0.4], "auto_points": 2, "teleop_points": 1 } ],
            "timing": { "auto": 15, "teleop": 135 }, "start": { "pos": [-6, 0], "yaw_deg": 0 } }"#).unwrap();
        let f = find("my-game", &[root.clone()]).unwrap();
        assert_eq!(f.dir.as_deref(), Some(pack.as_path()));
        let mut lib = library::Library::builtin();
        assert!(!f.pack.check(&lib).is_empty(), "without its pieces the WIDGET is unknown");
        lib.load_overlay(&pack).unwrap();
        assert!(f.pack.check(&lib).is_empty(), "{:?}", f.pack.check(&lib));
        let w = crate::world::World::new(&model::Project::new("t"), &lib, crate::world::Scene::field(&f.pack)).unwrap();
        assert_eq!(w.piece_positions().len(), 1);
        assert!(list(&[root]).iter().any(|x| x.0 == "my-game"));
    }

    #[test]
    fn the_new_game_template_reads_clean() {
        let root = dir("template");
        let t = root.join("new-game");
        std::fs::create_dir_all(&t).unwrap();
        std::fs::write(t.join("game.json"), include_str!("../../../assets/games/template/game.json")).unwrap();
        std::fs::write(t.join("pieces.json"), include_str!("../../../assets/games/template/pieces.json")).unwrap();
        let f = find("new-game", &[root]).unwrap();
        assert!(f.pack.robot_size.is_none());
        let mut lib = library::Library::builtin();
        lib.load_overlay(&t).unwrap();
        assert!(f.pack.check(&lib).is_empty(), "{:?}", f.pack.check(&lib));
        assert_eq!(f.pack.zones.len(), 2);
        let w = crate::world::World::new(&model::Project::new("t"), &lib, crate::world::Scene::field(&f.pack)).unwrap();
        assert!(w.engine.finite());
    }

    #[test]
    fn kickoff_size_limits_can_be_added_to_an_existing_pack() {
        let mut pack: serde_json::Value = serde_json::from_str(include_str!("../../../assets/games/template/game.json")).unwrap();
        pack["robot_size"] = serde_json::json!({"perimeter": 3.0, "start_height": 1.2, "start_extension": 0.0, "extension": 0.5});
        let rules = GamePack::parse(&pack.to_string()).unwrap().robot_size.unwrap();
        assert_eq!(rules.operating_height, None);
        assert!(!rules.one_side);
        pack["robot_size"]["start_height"] = serde_json::json!(0.0);
        assert!(GamePack::parse(&pack.to_string()).unwrap_err().contains("robot_size"));
    }

    #[test]
    fn a_broken_pack_says_where() {
        let root = dir("broken");
        std::fs::create_dir_all(root.join("oops")).unwrap();
        std::fs::write(root.join("oops/game.json"), "{\n  \"id\": \"oops\",\n  \"name\": \"Oops\"\n  \"field\": {}\n}").unwrap();
        let l = list(&[root]);
        let (_, _, r) = l.iter().find(|x| x.0 == "oops").unwrap();
        let e = r.as_ref().unwrap_err();
        assert!(e.contains("line 4"), "{e}");
    }
}
