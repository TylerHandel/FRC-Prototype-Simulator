//! Templates carry the hard parts (interface rule 4): a few numbers build a mechanism's links,
//! joints, drives, rollers, pickup and holders. Changing the numbers rebuilds it in place, keeping
//! the ids of what it made so presets and bindings still point at the same drives.
use crate::math::{self, axis_angle, norm, scale, V3};
use crate::*;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};

const IN: f64 = 0.0254;
const DEG: f64 = std::f64::consts::PI / 180.0;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Template {
    #[serde(default)]
    pub wheel_edits: library::profile::WheelEdits,
    pub mount: Mount,
    pub params: Params,
}

/// Where a mechanism attaches: to the chassis (`on` None) at `offset` in the robot frame, or to
/// another mechanism's tip, `offset` from it.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct Mount {
    #[serde(default)]
    pub on: Option<Id>,
    pub offset: V3,
    /// Roll about forward, pitch about left, yaw about up, in the mounting frame.
    #[serde(default, skip_serializing_if = "zero_angles")]
    pub rotation_deg: V3,
}

fn zero_angles(v: &V3) -> bool { *v == [0.0; 3] }

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Rigging { Cascade, Continuous }

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "lowercase")]
pub enum Params {
    Elevator { stages: u32, travel: f64, height: f64, width: f64, rigging: Rigging, spool_diameter: f64, motor: String, motors: u32, ratio: f64, carriage_mass: f64, stage_mass: f64 },
    Arm { length: f64, width: f64, mass: f64, motor: String, motors: u32, ratio: f64, min_deg: f64, max_deg: f64, start_deg: f64 },
    Wrist { length: f64, width: f64, mass: f64, motor: String, motors: u32, ratio: f64, min_deg: f64, max_deg: f64, start_deg: f64 },
    Telescope { travel: f64, length: f64, mass: f64, motor: String, motors: u32, ratio: f64, spool_diameter: f64 },
    Intake { width: f64, height: f64, ramp_deg: f64, rollers: u32, wheel: String, wheels_per_roller: u32, motor: String, ratio: f64, mass: f64, deploy: bool, deploy_ratio: f64 },
    Claw { width: f64, gap: f64, depth: f64, #[serde(default)] open_plates: bool, wheel: String, motor: String, ratio: f64, mass: f64 },
    Shooter { wheel: String, width: f64, motor: String, motors: u32, ratio: f64, hood_deg: f64, mass: f64, efficiency: f64 },
    Turret { radius: f64, motor: String, ratio: f64, mass: f64, range_deg: f64 },
    Climber { length: f64, motor: String, motors: u32, ratio: f64, mass: f64 },
}

impl Params {
    pub fn kind(&self) -> MechKind {
        match self {
            Params::Elevator { .. } => MechKind::Elevator, Params::Arm { .. } => MechKind::Arm, Params::Wrist { .. } => MechKind::Wrist,
            Params::Telescope { .. } => MechKind::Telescope, Params::Intake { .. } => MechKind::Intake, Params::Claw { .. } => MechKind::Claw,
            Params::Shooter { .. } => MechKind::Shooter, Params::Turret { .. } => MechKind::Turret, Params::Climber { .. } => MechKind::Climber,
        }
    }
}

impl Template {
    /// a 2-stage cascade elevator at the robot's centre, for REEFSCAPE L4
    pub fn elevator_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [-0.05, 0.0, 0.09] }, params: Params::Elevator {
            stages: 2, travel: 1.45, height: 0.95, width: 0.3, rigging: Rigging::Cascade, spool_diameter: 1.75 * IN,
            motor: "kraken-x60-foc".into(), motors: 2, ratio: 5.0, carriage_mass: 3.0, stage_mass: 3.0 } }
    }
    pub fn arm_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [0.0, 0.0, 0.5] }, params: Params::Arm {
            length: 0.5, width: 0.1, mass: 3.0, motor: "kraken-x60-foc".into(), motors: 1, ratio: 60.0, min_deg: -60.0, max_deg: 120.0, start_deg: 90.0 } }
    }
    pub fn wrist_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [0.0, 0.0, 0.0] }, params: Params::Wrist {
            length: 0.18, width: 0.15, mass: 1.5, motor: "kraken-x44-foc".into(), motors: 1, ratio: 30.0, min_deg: -90.0, max_deg: 135.0, start_deg: 90.0 } }
    }
    pub fn telescope_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [0.0, 0.0, 0.0] }, params: Params::Telescope {
            travel: 0.5, length: 0.6, mass: 2.0, motor: "kraken-x60-foc".into(), motors: 1, ratio: 9.0, spool_diameter: 1.5 * IN } }
    }
    /// An over-the-bumper CORAL floor intake. Published intakes weigh 10 to 16 lb; this is 12.
    pub fn intake_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [0.0, 0.0, 0.0] }, params: Params::Intake {
            width: 0.5, height: 6.1 * IN, ramp_deg: 30.0, rollers: 2, wheel: "am-compliant-4in-35a".into(), wheels_per_roller: 4,
            motor: "kraken-x60-foc".into(), ratio: 3.0, mass: 5.4, deploy: false, deploy_ratio: 40.0 } }
    }
    pub fn claw_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [0.0, 0.0, 0.0] }, params: Params::Claw {
            width: 0.32, gap: 3.9 * IN, depth: 0.2, open_plates: false, wheel: "am-compliant-2in-35a".into(), motor: "kraken-x44-foc".into(), ratio: 3.0, mass: 2.0 } }
    }
    pub fn upright_coral(&mut self) {
        if let Params::Claw { gap, depth, open_plates, .. } = &mut self.params {
            self.mount.rotation_deg[0] = 90.;
            *gap = 4.25 * IN;
            *depth = 3.75 * IN;
            *open_plates = true;
        }
    }
    pub fn shooter_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [-0.1, 0.0, 0.45] }, params: Params::Shooter {
            wheel: "colson-4in".into(), width: 0.3, motor: "kraken-x60-foc".into(), motors: 2, ratio: 1.0, hood_deg: 55.0, mass: 4.0, efficiency: 0.45 } }
    }
    pub fn turret_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [0.0, 0.0, 0.25] }, params: Params::Turret {
            radius: 0.15, motor: "kraken-x44-foc".into(), ratio: 40.0, mass: 2.0, range_deg: 200.0 } }
    }
    pub fn climber_default() -> Self {
        Template { wheel_edits: Default::default(), mount: Mount { rotation_deg: [0.0; 3], on: None, offset: [-0.2, 0.0, 0.3] }, params: Params::Climber {
            length: 0.45, motor: "kraken-x60-foc".into(), motors: 1, ratio: 125.0, mass: 2.5 } }
    }
    pub fn default_for(kind: MechKind) -> Option<Self> {
        Some(match kind {
            MechKind::Elevator => Self::elevator_default(), MechKind::Arm => Self::arm_default(), MechKind::Wrist => Self::wrist_default(),
            MechKind::Telescope => Self::telescope_default(), MechKind::Intake => Self::intake_default(), MechKind::Claw => Self::claw_default(),
            MechKind::Shooter => Self::shooter_default(), MechKind::Turret => Self::turret_default(), MechKind::Climber => Self::climber_default(),
            MechKind::Custom => return None,
        })
    }
}

/// The point a mechanism mounted on this one attaches to, robot frame, design pose.
fn tip_pose(r: &Robot, m: &Mechanism) -> Pose {
    let Some(t) = &m.template else {
        return Pose::at(m.links.last().and_then(|l| r.link(*l)).and_then(|l| l.shapes.first()).map_or([0.0; 3], |s| s.pose.pos));
    };
    let tip = match &t.params {
        Params::Elevator { height, .. } => [0.12, 0.0, height * 0.35],
        Params::Arm { length, .. } | Params::Wrist { length, .. } | Params::Telescope { length, .. } => [*length, 0.0, 0.0],
        Params::Turret { .. } => [0.0, 0.0, 0.08],
        Params::Climber { length, .. } => [0.0, 0.0, *length],
        Params::Intake { .. } | Params::Claw { .. } | Params::Shooter { .. } => [0.0; 3],
    };
    geometry_pose(r, t).mul(&Pose::at(tip))
}

pub fn tip(r: &Robot, m: &Mechanism) -> V3 { tip_pose(r, m).pos }

pub fn mount_frame(r: &Robot, on: Option<Id>) -> Pose {
    on.and_then(|id| r.mechanism(id)).map_or_else(Pose::default, |m| tip_pose(r, m))
}

pub fn mount_point(r: &Robot, mount: &Mount) -> V3 {
    mount_frame(r, mount.on).apply(mount.offset)
}

fn local_pivot(r: &Robot, t: &Template) -> V3 {
    if matches!(t.params, Params::Intake { .. }) {
        let front = if t.mount.on.is_none() { r.frame.length / 2.0 + r.frame.bumper_thickness } else { 0.0 };
        [front - 0.04, 0.0, r.frame.bumper_bottom + r.frame.bumper_height + 0.06]
    } else { [0.0; 3] }
}

pub fn placement_anchor(r: &Robot, t: &Template) -> V3 {
    mount_frame(r, t.mount.on).apply(math::add(t.mount.offset, local_pivot(r, t)))
}

/// Maps a stock template's geometry into robot design coordinates, rotating about its attachment.
pub fn geometry_pose(r: &Robot, t: &Template) -> Pose {
    let pivot = local_pivot(r, t);
    let q = math::euler_to_quat(t.mount.rotation_deg.map(f64::to_radians));
    let shift = math::sub(pivot, math::qrot(q, pivot));
    mount_frame(r, t.mount.on).mul(&Pose::new(math::add(t.mount.offset, shift), q))
}

pub(crate) fn detached_mount(r: &Robot, t: &Template) -> Mount {
    let pivot = placement_anchor(r, t);
    let rotation_deg = geometry_pose(r, t).euler_deg();
    let mut detached = t.clone();
    detached.mount.on = None;
    Mount { on: None, offset: math::sub(pivot, local_pivot(r, &detached)), rotation_deg }
}

fn mount_link(r: &Robot, mount: &Mount) -> Id {
    mount.on.and_then(|id| r.mechanism(id)).and_then(|m| m.end_link()).unwrap_or(CHASSIS)
}

/// Adds a mechanism built from a template; returns its id.
pub fn add(r: &mut Robot, t: Template) -> anyhow::Result<Id> {
    let id = r.id();
    build(r, id, t, &mut Ids::default())?;
    Ok(id)
}

/// An attachment must end at the chassis without revisiting the assembly being moved.
pub fn can_mount(r: &Robot, child: Id, mut parent: Option<Id>) -> bool {
    for _ in 0..=r.mechanisms.len() {
        let Some(id) = parent else { return true };
        if id == child { return false; }
        let Some(m) = r.mechanism(id) else { return false };
        parent = m.template.as_ref().and_then(|t| t.mount.on);
    }
    false
}

/// Rebuilds a template mechanism after its numbers changed. Each part it makes keeps the id of the
/// part that played its role, so presets and bindings still point at the same drives, and the
/// owner's own edits to those parts (gains, limits, names, masses) are kept.
pub fn rebuild(r: &mut Robot, id: Id, t: Template) -> anyhow::Result<()> {
    // What the templates in this assembly make as they stand, before anything changes: the common
    // ancestor that tells the owner's own edits (kept) from the template's numbers (redone).
    let mut bases = HashMap::new();
    collect_bases(r, id, &mut bases);
    let beams = beams_on(r, id);
    rebuild_tree(r, id, t, &bases)?;
    move_beams(r, beams);
    Ok(())
}

/// Rebuilds every mechanism on the chassis, and everything mounted on them, after a change to the
/// robot they sit on (its frame). `before` is the robot as it was before that change: what the
/// templates made on it tells the owner's edits, which are kept, from the templates' own numbers.
pub fn rebuild_all(r: &mut Robot, before: &Robot) -> anyhow::Result<()> {
    let roots: Vec<(Id, Template)> = r.mechanisms.iter().filter_map(|m| Some((m.id, m.template.clone()?))).filter(|(_, t)| t.mount.on.is_none()).collect();
    let mut result = Ok(());
    for (id, t) in roots {
        let mut bases = HashMap::new();
        collect_bases(before, id, &mut bases);
        let beams = beams_on(before, id);
        match rebuild_tree(r, id, t, &bases) {
            Ok(()) => move_beams(r, beams),
            Err(e) => if result.is_ok() { result = Err(e); },
        }
    }
    result
}

/// Beam endpoints are stored in design coordinates. Keep their local positions even when an edit
/// rotates a carrier several levels above the sensor's own link: each beam on the assembly at `id`,
/// with its owner's placement on `before`.
fn beams_on(before: &Robot, id: Id) -> Vec<(usize, Id, Pose, V3, V3)> {
    let mut beams = Vec::new();
    for (i, sensor) in before.sensors.iter().enumerate() {
        let Sensor::BeamBreak { link, from, to, .. } = sensor else { continue };
        let Some(m) = before.mechanism_of_link(*link) else { continue };
        if can_mount(before, id, Some(m.id)) { continue; }
        if let Some(t) = &m.template { beams.push((i, m.id, geometry_pose(before, t), *from, *to)); }
    }
    beams
}

fn move_beams(r: &mut Robot, beams: Vec<(usize, Id, Pose, V3, V3)>) {
    for (i, owner, old, a, b) in beams {
        let Some(t) = r.mechanism(owner).and_then(|m| m.template.as_ref()) else { continue };
        let new = geometry_pose(r, t);
        if new != old && let Some(Sensor::BeamBreak { from, to, .. }) = r.sensors.get_mut(i) {
            let change = new.mul(&old.inverse());
            *from = change.apply(a);
            *to = change.apply(b);
        }
    }
}

fn rebuild_tree(r: &mut Robot, id: Id, t: Template, bases: &HashMap<Id, Parts>) -> anyhow::Result<()> {
    anyhow::ensure!(can_mount(r, id, t.mount.on), "Choose a mount outside this mechanism's own assembly.");
    let old = r.mechanism(id).cloned().ok_or_else(|| anyhow::anyhow!("no mechanism {id}"))?;
    let ours = parts(r, &old);
    let base = bases.get(&id);
    // each part keeps the id of the part that played its role (by its template name in the base)
    let mut ids = match base { Some(base) => Ids::by_role(base, &ours), None => Ids::in_order(&ours) };
    let (name, fidelity, color) = (old.name.clone(), old.fidelity, old.color.clone());
    // mechanisms mounted on this one keep their mount
    let children: Vec<Id> = r.mechanisms.iter().filter(|m| m.template.as_ref().is_some_and(|t| t.mount.on == Some(id))).map(|m| m.id).collect();
    let mut presets = r.controls.presets.clone();
    // A stock "up" or "mid" command follows the resized elevator. Preserve edited setpoints.
    if let Some(Params::Elevator { travel, stages, .. }) = old.template.as_ref().map(|t| &t.params)
        && let Params::Elevator { travel: new_travel, stages: new_stages, .. } = &t.params
    {
        let drive = ours.drives.first().map(|d| d.id);
        for p in &mut presets {
            let fraction = match p.name.as_str() { "Elevator up" => 1.0, "Elevator mid" => 0.5, _ => continue };
            if let [target] = p.targets.as_mut_slice() && Some(target.drive) == drive
                && (target.value - travel / (*stages).clamp(1, 4) as f64 * fraction).abs() < 1e-9
            {
                target.value = new_travel / (*new_stages).clamp(1, 4) as f64 * fraction;
            }
        }
    }
    let bindings = r.controls.bindings.clone();
    let (n_presets, n_bindings) = (r.controls.presets.len(), r.controls.bindings.len());
    remove_owned(r, &old);
    let at = r.mechanisms.iter().position(|m| m.id == id).unwrap_or(r.mechanisms.len());
    r.mechanisms.retain(|m| m.id != id);
    build(r, id, t, &mut ids)?;
    // the owner's edits since the template last built it, field by field, over the new build
    if let Some(base) = base { keep_edits(r, id, &ours, base); }
    // put it back where it was, with its own name, fidelity and color
    if let Some(i) = r.mechanisms.iter().position(|m| m.id == id) {
        let mut m = r.mechanisms.remove(i);
        if base.is_none() { m.name = name; m.fidelity = fidelity; m.color = color; }
        r.mechanisms.insert(at.min(r.mechanisms.len()), m);
    }
    // The owner's presets and bindings, less what pointed at parts that are gone, and what the
    // build added for parts that are new (a deploy pivot's "out" and "in").
    let drives: Vec<Id> = r.drives.iter().map(|d| d.id).collect();
    let added_presets = r.controls.presets.split_off(n_presets.min(r.controls.presets.len()));
    let added_bindings = r.controls.bindings.split_off(n_bindings.min(r.controls.bindings.len()));
    r.controls.presets = presets.into_iter().filter_map(|mut p| {
        let had = !p.targets.is_empty();
        p.targets.retain(|t| drives.contains(&t.drive));
        (!had || !p.targets.is_empty()).then_some(p)
    }).chain(added_presets).collect();
    let presets: Vec<Id> = r.controls.presets.iter().map(|p| p.id).collect();
    r.controls.bindings = bindings.into_iter().filter(|b| match &b.action {
        Action::Run { drive, .. } => drives.contains(drive),
        Action::Preset { preset } => presets.contains(preset),
        _ => true,
    }).collect();
    for b in added_bindings { if !r.controls.bindings.iter().any(|x| x.button == b.button) { r.controls.bindings.push(b); } }
    for c in children {
        if let Some(t) = r.mechanism(c).and_then(|m| m.template.clone()) { rebuild_tree(r, c, t, bases)?; }
    }
    Ok(())
}

/// One mechanism's parts, by kind.
#[derive(Debug, Clone)]
struct Parts { mech: Mechanism, links: Vec<Link>, joints: Vec<Joint>, drives: Vec<Drive>, shafts: Vec<Shaft>, rollers: Vec<Roller> }

fn parts(r: &Robot, m: &Mechanism) -> Parts {
    let joints: Vec<Joint> = r.joints.iter().filter(|j| m.links.contains(&j.child)).cloned().collect();
    let shafts: Vec<Shaft> = r.shafts.iter().filter(|s| m.links.contains(&s.link)).cloned().collect();
    let (jids, sids): (Vec<Id>, Vec<Id>) = (joints.iter().map(|j| j.id).collect(), shafts.iter().map(|s| s.id).collect());
    Parts {
        mech: m.clone(),
        links: m.links.iter().filter_map(|l| r.link(*l).cloned()).collect(),
        drives: r.drives.iter().filter(|d| match d.target { DriveTarget::Joint { joint, .. } => jids.contains(&joint), DriveTarget::Shaft { shaft } => sids.contains(&shaft) }).cloned().collect(),
        rollers: r.rollers.iter().filter(|x| sids.contains(&x.shaft)).cloned().collect(),
        joints, shafts,
    }
}

/// What a mechanism's template, as it stands, makes on this robot, each part with the id it was
/// given the last time the template built it: the parts before the owner's edits.
fn base_parts(r: &Robot, old: &Mechanism) -> Option<Parts> {
    let t = old.template.clone()?;
    let made = |ids: &mut Ids| -> Option<Parts> {
        let mut b = r.clone();
        remove_owned(&mut b, old);
        b.mechanisms.retain(|m| m.id != old.id);
        build(&mut b, old.id, t.clone(), ids).ok()?;
        let m = b.mechanism(old.id)?.clone();
        Some(parts(&b, &m))
    };
    // the names the template gives its parts, in the order it makes them; then the same build with
    // each part taking the id of the part of the mechanism that has its name, and the parts the
    // owner renamed taking the ids left over, in order (a part the owner deleted gets a new id)
    let names = made(&mut Ids::default())?;
    made(&mut Ids::planned(&names, &parts(r, old)))
}

/// The bases of a mechanism and of everything mounted on it, from the robot as it is now.
fn collect_bases(r: &Robot, id: Id, out: &mut HashMap<Id, Parts>) {
    if out.contains_key(&id) { return; }
    if let Some(p) = r.mechanism(id).and_then(|m| base_parts(r, m)) { out.insert(id, p); }
    let children: Vec<Id> = r.mechanisms.iter().filter(|m| m.template.as_ref().is_some_and(|t| t.mount.on == Some(id))).map(|m| m.id).collect();
    for c in children { collect_bases(r, c, out); }
}

/// A three-way merge, field by field: where the owner changed a field from what the template made
/// (`ours` against `base`), theirs is kept; everywhere else the new build's (`theirs`) stands.
/// Fields named in `structural` always come from the new build.
fn merged<T: Serialize + serde::de::DeserializeOwned + Clone>(ours: &T, base: &T, theirs: &T, structural: &[&str]) -> T {
    let (Ok(o), Ok(b), Ok(t)) = (serde_json::to_value(ours), serde_json::to_value(base), serde_json::to_value(theirs)) else { return theirs.clone() };
    serde_json::from_value(merge_value(&o, &b, t, structural)).unwrap_or_else(|_| theirs.clone())
}

/// Objects with the same fields on all three sides (a drive's gains, a pickup's box) merge field by
/// field; anything else (a list, a number, an enum that changed variant) is taken whole.
fn merge_value(o: &serde_json::Value, b: &serde_json::Value, t: serde_json::Value, structural: &[&str]) -> serde_json::Value {
    use serde_json::Value;
    if o == b { return t; }
    let (Value::Object(oo), Value::Object(bo), Value::Object(mut to)) = (o, b, t.clone()) else { return o.clone() };
    let same_shape = oo.keys().eq(bo.keys()) && bo.keys().eq(to.keys());
    if !same_shape && structural.is_empty() { return o.clone(); }
    let keys: std::collections::BTreeSet<String> = oo.keys().chain(bo.keys()).cloned().collect();
    for k in keys {
        if structural.contains(&k.as_str()) { continue; }
        match (oo.get(&k), bo.get(&k)) {
            (Some(ov), Some(bv)) => {
                let tv = to.get(&k).cloned().unwrap_or(Value::Null);
                to.insert(k, merge_value(ov, bv, tv, &[]));
            }
            (Some(ov), None) => { to.insert(k, ov.clone()); }
            (None, Some(_)) => { to.remove(&k); }
            (None, None) => {}
        }
    }
    Value::Object(to)
}

/// Carries the owner's edits (a drive's gains, limits and name, a joint's damping, a link's mass, a
/// roller's wheel, the mechanism's pickup) from `ours` over the rebuilt parts, against `base`.
fn keep_edits(r: &mut Robot, id: Id, ours: &Parts, base: &Parts) {
    fn each<T: Serialize + serde::de::DeserializeOwned + Clone>(new: &mut [T], ours: &[T], base: &[T], id_of: impl Fn(&T) -> Id) {
        for x in new.iter_mut() {
            let i = id_of(x);
            if let (Some(o), Some(b)) = (ours.iter().find(|o| id_of(o) == i), base.iter().find(|b| id_of(b) == i)) {
                *x = merged(o, b, x, &["id"]);
            }
        }
    }
    each(&mut r.links, &ours.links, &base.links, |x| x.id);
    each(&mut r.joints, &ours.joints, &base.joints, |x| x.id);
    each(&mut r.drives, &ours.drives, &base.drives, |x| x.id);
    each(&mut r.shafts, &ours.shafts, &base.shafts, |x| x.id);
    each(&mut r.rollers, &ours.rollers, &base.rollers, |x| x.id);
    if let Some(m) = r.mechanisms.iter_mut().find(|m| m.id == id) {
        *m = merged(&ours.mech, &base.mech, m, &["id", "kind", "links", "template"]);
    }
}

fn remove_owned(r: &mut Robot, m: &Mechanism) {
    let links = m.links.clone();
    let joints: Vec<Id> = r.joints.iter().filter(|j| links.contains(&j.child)).map(|j| j.id).collect();
    let shafts: Vec<Id> = r.shafts.iter().filter(|s| links.contains(&s.link)).map(|s| s.id).collect();
    r.links.retain(|l| !links.contains(&l.id));
    r.joints.retain(|j| !joints.contains(&j.id));
    r.rollers.retain(|x| !shafts.contains(&x.shaft));
    r.shafts.retain(|s| !shafts.contains(&s.id));
    r.drives.retain(|d| match d.target {
        DriveTarget::Joint { joint, .. } => !joints.contains(&joint),
        DriveTarget::Shaft { shaft } => !shafts.contains(&shaft),
    });
}

/// Ids for the parts a template makes. A rebuild gives each part the id of the part that played
/// the same role (the same kind of part with the same template name), so presets, bindings and
/// edits follow the role, not the order the parts happen to be made in.
#[derive(Default)]
struct Ids { plan: HashMap<PartKind, VecDeque<Option<Id>>>, roles: HashMap<(PartKind, String), VecDeque<Id>>, order: HashMap<PartKind, VecDeque<Id>> }

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum PartKind { Link, Joint, Drive, Shaft, Roller }

impl Ids {
    /// the ids `ours` has, by the name each one's part has in `names` (the base build, whose names
    /// are the template's even where the owner renamed a part)
    fn by_role(names: &Parts, ours: &Parts) -> Self {
        let mut ids = Ids::default();
        let mut add = |kind: PartKind, list: Vec<(Id, &str)>, have: Vec<Id>| {
            for (id, name) in list { if have.contains(&id) { ids.roles.entry((kind, name.to_string())).or_default().push_back(id); } }
        };
        add(PartKind::Link, names.links.iter().map(|x| (x.id, x.name.as_str())).collect(), ours.links.iter().map(|x| x.id).collect());
        add(PartKind::Joint, names.joints.iter().map(|x| (x.id, x.name.as_str())).collect(), ours.joints.iter().map(|x| x.id).collect());
        add(PartKind::Drive, names.drives.iter().map(|x| (x.id, x.name.as_str())).collect(), ours.drives.iter().map(|x| x.id).collect());
        add(PartKind::Shaft, names.shafts.iter().map(|x| (x.id, x.name.as_str())).collect(), ours.shafts.iter().map(|x| x.id).collect());
        add(PartKind::Roller, names.rollers.iter().map(|x| (x.id, x.name.as_str())).collect(), ours.rollers.iter().map(|x| x.id).collect());
        ids
    }
    /// the ids `p` has, handed out again in the order its template makes things (how it was built)
    fn in_order(p: &Parts) -> Self {
        let mut ids = Ids::default();
        ids.order.insert(PartKind::Link, p.links.iter().map(|x| x.id).collect());
        ids.order.insert(PartKind::Joint, p.joints.iter().map(|x| x.id).collect());
        ids.order.insert(PartKind::Drive, p.drives.iter().map(|x| x.id).collect());
        ids.order.insert(PartKind::Shaft, p.shafts.iter().map(|x| x.id).collect());
        ids.order.insert(PartKind::Roller, p.rollers.iter().map(|x| x.id).collect());
        ids
    }
    /// for a build that makes the parts in `made`: each gets the id of the part in `ours` with its
    /// name, and the rest the ids of the parts of `ours` no name matched, in order
    fn planned(made: &Parts, ours: &Parts) -> Self {
        fn plan(made: Vec<&str>, ours: Vec<(Id, &str)>) -> VecDeque<Option<Id>> {
            let mut free: Vec<Option<(Id, &str)>> = ours.into_iter().map(Some).collect();
            let mut slots: Vec<Option<Id>> = made.iter().map(|n| {
                let i = free.iter().position(|f| f.is_some_and(|(_, m)| m == *n))?;
                free[i].take().map(|(id, _)| id)
            }).collect();
            let mut rest = free.into_iter().flatten().map(|(id, _)| id);
            for slot in &mut slots { if slot.is_none() { *slot = rest.next(); } }
            slots.into()
        }
        let mut ids = Ids::default();
        ids.plan.insert(PartKind::Link, plan(made.links.iter().map(|x| x.name.as_str()).collect(), ours.links.iter().map(|x| (x.id, x.name.as_str())).collect()));
        ids.plan.insert(PartKind::Joint, plan(made.joints.iter().map(|x| x.name.as_str()).collect(), ours.joints.iter().map(|x| (x.id, x.name.as_str())).collect()));
        ids.plan.insert(PartKind::Drive, plan(made.drives.iter().map(|x| x.name.as_str()).collect(), ours.drives.iter().map(|x| (x.id, x.name.as_str())).collect()));
        ids.plan.insert(PartKind::Shaft, plan(made.shafts.iter().map(|x| x.name.as_str()).collect(), ours.shafts.iter().map(|x| (x.id, x.name.as_str())).collect()));
        ids.plan.insert(PartKind::Roller, plan(made.rollers.iter().map(|x| x.name.as_str()).collect(), ours.rollers.iter().map(|x| (x.id, x.name.as_str())).collect()));
        ids
    }
    fn take(&mut self, r: &mut Robot, kind: PartKind, name: &str) -> Id {
        if let Some(slot) = self.plan.get_mut(&kind).and_then(VecDeque::pop_front) { return slot.unwrap_or_else(|| r.id()); }
        if let Some(id) = self.roles.get_mut(&(kind, name.to_string())).and_then(VecDeque::pop_front) { return id; }
        if let Some(id) = self.order.get_mut(&kind).and_then(VecDeque::pop_front) { return id; }
        r.id()
    }
}

fn bx(name: &str, center: V3, size: V3, color: &str) -> Shape {
    Shape { name: name.into(), kind: ShapeKind::Box { size }, pose: Pose::at(center), color: Some(color.into()), role: ShapeRole::Body }
}

fn link(r: &mut Robot, ids: &mut Ids, name: &str, shapes: Vec<Shape>, mass: f64, color: &str) -> Id {
    let id = ids.take(r, PartKind::Link, name);
    r.links.push(Link { id, name: name.into(), shapes, parts: vec![], mass: Some(mass), color: color.into(), collision: Collision::Simple, material: None });
    id
}

#[allow(clippy::too_many_arguments)]
fn joint(r: &mut Robot, ids: &mut Ids, name: &str, kind: JointKind, parent: Id, child: Id, anchor: V3, axis: V3, range: Option<[f64; 2]>, initial: f64) -> Id {
    let id = ids.take(r, PartKind::Joint, name);
    r.joints.push(Joint { id, name: name.into(), kind, parent, child, anchor, axis, range, initial, damping: 0.0, friction: 0.0, follows: None, spring: None, source: "template".into() });
    id
}

#[allow(clippy::too_many_arguments)]
fn drive(r: &mut Robot, ids: &mut Ids, name: &str, motor: &str, count: u32, ratio: f64, target: DriveTarget, control: Control, stator: f64) -> Id {
    let id = ids.take(r, PartKind::Drive, name);
    r.drives.push(Drive { id, name: name.into(), motor: motor.into(), count, ratio, efficiency: 0.9, stator_limit: stator, supply_limit: 60.0, target, control, brake: true });
    id
}

fn shaft(r: &mut Robot, ids: &mut Ids, name: &str, on: Id, inertia: f64) -> Id {
    let id = ids.take(r, PartKind::Shaft, name);
    r.shafts.push(Shaft { id, name: name.into(), link: on, inertia, drag: 2e-4 });
    id
}

/// rollers across a width: one per wheel, evenly spaced, on one shaft
#[allow(clippy::too_many_arguments)]
fn rollers(r: &mut Robot, ids: &mut Ids, name: &str, sh: Id, center: V3, axis: V3, width: f64, wheel: &str, n: u32, wheel_width: f64) {
    let n = n.max(1);
    let a = norm(axis);
    for i in 0..n {
        let f = if n == 1 { 0.0 } else { (i as f64 / (n - 1) as f64 - 0.5) * (width - wheel_width) };
        let roller_name = if n == 1 { name.to_string() } else { format!("{name} {}", i + 1) };
        let id = ids.take(r, PartKind::Roller, &roller_name);
        r.rollers.push(Roller { id, name: roller_name, shaft: sh, ratio: 1.0,
            center: math::add(center, scale(a, f)), axis: a, width: if n == 1 { width } else { wheel_width }, wheel: wheel.into(), diameter: None,
            kind: RollerKind::Plain, part: None });
    }
}

fn wheel_size(wheel: &str) -> (f64, f64) {
    static LIB: std::sync::OnceLock<library::Library> = std::sync::OnceLock::new();
    LIB.get_or_init(library::Library::builtin).wheel(wheel).map_or((0.0254, 0.0254), |w| (w.radius(), w.width()))
}

fn build(r: &mut Robot, id: Id, t: Template, ids: &mut Ids) -> anyhow::Result<()> {
    let placement = geometry_pose(r, &t);
    let base = [0.0; 3];
    let (first_link, first_joint, first_roller) = (r.links.len(), r.joints.len(), r.rollers.len());
    let parent = mount_link(r, &t.mount);
    let kind = t.params.kind();
    let mut m = Mechanism { id, name: kind.label().into(), kind, fidelity: Fidelity::Concept, links: vec![], template: None,
        pickup: None, holders: vec![], color: String::new() };
    let mut new_presets: Vec<(String, Id, f64)> = vec![];
    let mut new_bindings: Vec<Binding> = vec![];
    match &t.params {
        Params::Elevator { stages, travel, height, width, spool_diameter, motor, motors, ratio, carriage_mass, stage_mass, .. } => {
            m.color = "#e2a03f".into();
            let n = (*stages).clamp(1, 4);
            let per = travel / n as f64;
            let tube = 0.04;
            let upr = |name: &str, x: f64, z0: f64, h: f64, w: f64, c: &str| vec![
                bx(&format!("{name} left"), math::add(base, [x, w / 2.0, z0 + h / 2.0]), [tube, tube, h], c),
                bx(&format!("{name} right"), math::add(base, [x, -w / 2.0, z0 + h / 2.0]), [tube, tube, h], c),
                bx(&format!("{name} top"), math::add(base, [x, 0.0, z0 + h - tube / 2.0]), [tube, w, tube], c),
            ];
            let base_link = link(r, ids, "Elevator base", upr("fixed stage", 0.0, 0.0, *height, *width, "#b9bec4"), *stage_mass, "#b9bec4");
            joint(r, ids, "Elevator mount", JointKind::Fixed, parent, base_link, base, [0.0, 0.0, 1.0], None, 0.0);
            m.links.push(base_link);
            let mut prev = base_link;
            let mut first_joint = 0;
            for k in 1..=n {
                let last = k == n;
                let x = 0.045 * k as f64;
                let w = width - 0.03 * k as f64;
                let (shapes, mass, name) = if last {
                    (vec![bx("carriage", math::add(base, [x + 0.04, 0.0, height * 0.35]), [0.08, w, 0.22], "#e2a03f")], *carriage_mass, "Carriage".to_string())
                } else {
                    (upr(&format!("stage {k}"), x, 0.03 * k as f64, height - 0.03 * k as f64, w, "#cfd4da"), *stage_mass, format!("Stage {k}"))
                };
                let l = link(r, ids, &name, shapes, mass, "#cfd4da");
                let j = joint(r, ids, &format!("{name} slide"), JointKind::Slide, prev, l, math::add(base, [x, 0.0, 0.0]), [0.0, 0.0, 1.0], Some([0.0, per]), 0.0);
                if k == 1 { first_joint = j; } else if let Some(jj) = r.joint_mut(j) { jj.follows = Some(Follow { joint: first_joint, ratio: 1.0 }); }
                m.links.push(l);
                prev = l;
            }
            let d = drive(r, ids, "Elevator motors", motor, *motors, *ratio, DriveTarget::Joint { joint: first_joint, spool_radius: spool_diameter / 2.0 }, Control::Ideal, 60.0);
            new_presets.push(("Elevator down".into(), d, 0.0));
            new_presets.push(("Elevator mid".into(), d, per * 0.5));
            new_presets.push(("Elevator up".into(), d, per));
        }
        Params::Arm { length, width, mass, motor, motors, ratio, min_deg, max_deg, start_deg }
        | Params::Wrist { length, width, mass, motor, motors, ratio, min_deg, max_deg, start_deg } => {
            let wrist = matches!(t.params, Params::Wrist { .. });
            let name = if wrist { "Wrist" } else { "Arm" };
            m.color = if wrist { "#7fb35a".into() } else { "#4f8fd6".into() };
            let l = link(r, ids, name, vec![bx(&format!("{} body", name.to_lowercase()), math::add(base, [length / 2.0, 0.0, 0.0]), [*length, *width, 0.05], &m.color)], *mass, &m.color);
            // about -y, so a positive angle lifts the tip
            let j = joint(r, ids, &format!("{name} pivot"), JointKind::Hinge, parent, l, base, [0.0, -1.0, 0.0], Some([min_deg * DEG, max_deg * DEG]), start_deg * DEG);
            m.links.push(l);
            let d = drive(r, ids, &format!("{name} motor"), motor, *motors, *ratio, DriveTarget::Joint { joint: j, spool_radius: 0.0 }, Control::Ideal, 60.0);
            new_presets.push((format!("{name} stow"), d, start_deg * DEG));
            new_presets.push((format!("{name} level"), d, 0.0));
            new_presets.push((format!("{name} up"), d, (max_deg * 0.8).min(90.0) * DEG));
        }
        Params::Telescope { travel, length, mass, motor, motors, ratio, spool_diameter } => {
            m.color = "#9b6fd0".into();
            let l = link(r, ids, "Telescope", vec![bx("inner tube", math::add(base, [length / 2.0, 0.0, 0.0]), [*length, 0.05, 0.05], "#9b6fd0")], *mass, "#9b6fd0");
            let j = joint(r, ids, "Telescope slide", JointKind::Slide, parent, l, base, [1.0, 0.0, 0.0], Some([0.0, *travel]), 0.0);
            m.links.push(l);
            let d = drive(r, ids, "Telescope motor", motor, *motors, *ratio, DriveTarget::Joint { joint: j, spool_radius: spool_diameter / 2.0 }, Control::Ideal, 60.0);
            new_presets.push(("Telescope in".into(), d, 0.0));
            new_presets.push(("Telescope out".into(), d, *travel));
        }
        Params::Intake { width, height, ramp_deg, rollers: nr, wheel, wheels_per_roller, motor, ratio, mass, deploy, deploy_ratio } => {
            m.color = "#3fae6a".into();
            let (rr, ww) = wheel_size(wheel);
            // An over-the-bumper ground intake. A ramp rises at `ramp_deg` from the carpet in front
            // of the bumper to just over the bumper's top; the rollers sit `height` (centre to
            // ramp) above it, so the squeeze on a piece is the same all the way up. The front
            // roller grabs a piece off the carpet; the back one pushes it over the top.
            let f = &r.frame;
            let front = f.length / 2.0 + f.bumper_thickness;
            let bumper_top = f.bumper_bottom + f.bumper_height;
            let base = if t.mount.on.is_some() { base } else { math::add(base, [front, 0.0, 0.0]) };
            let th = ramp_deg.clamp(10.0, 60.0) * DEG;
            let r1 = math::add(base, [-0.06, 0.0, bumper_top + 0.02]);
            let run = (r1[2] - base[2] - 0.004) / th.tan();
            let r0 = [r1[0] + run, r1[1], base[2] + 0.004];
            let along = math::sub(r1, r0);
            let ramp_len = math::len(along);
            let d = norm(along);
            // the ramp's upward normal: up and a little forward
            let up = [th.sin(), 0.0, th.cos()];
            let c0 = math::add(math::lerp(r0, r1, (0.6 * rr / ramp_len).min(0.3)), scale(up, *height));
            let ramp = Shape { name: "ramp".into(), kind: ShapeKind::Box { size: [ramp_len, *width, 0.006] },
                pose: Pose::new(math::sub(math::lerp(r0, r1, 0.5), scale(up, 0.003)), math::quat_from_to([1.0, 0.0, 0.0], d)), color: Some("#9fc3e6".into()), role: ShapeRole::Guide };
            let side = |y: f64| bx("side plate", [ (c0[0] + r1[0]) / 2.0, y, (c0[2] + r1[2]) / 2.0 + 0.02 ], [c0[0] - r1[0] + 2.0 * rr + 0.04, 0.006, 2.0 * rr + 0.12], "#3fae6a");
            let shapes = vec![ramp, side(width / 2.0 + 0.01), side(-width / 2.0 - 0.01)];
            let l = link(r, ids, "Intake", shapes, *mass, "#3fae6a");
            let pivot = local_pivot(r, &t);
            if *deploy {
                let j = joint(r, ids, "Intake deploy", JointKind::Hinge, parent, l, pivot, [0.0, -1.0, 0.0], Some([0.0, 100.0 * DEG]), 0.0);
                let dd = drive(r, ids, "Intake deploy motor", motor, 1, *deploy_ratio, DriveTarget::Joint { joint: j, spool_radius: 0.0 }, Control::Ideal, 40.0);
                new_presets.push(("Intake out".into(), dd, 0.0));
                new_presets.push(("Intake in".into(), dd, 90.0 * DEG));
            } else {
                joint(r, ids, "Intake mount", JointKind::Fixed, parent, l, pivot, [0.0, 0.0, 1.0], None, 0.0);
            }
            m.links.push(l);
            let sh = shaft(r, ids, "Intake rollers", l, 3e-4);
            rollers(r, ids, "Front roller", sh, c0, [0.0, 1.0, 0.0], *width, wheel, *wheels_per_roller, ww);
            if *nr >= 2 {
                // near the ramp's top
                let at = math::add(math::lerp(r0, r1, 0.8), scale(up, *height));
                rollers(r, ids, "Back roller", sh, at, [0.0, 1.0, 0.0], *width, wheel, *wheels_per_roller, ww);
            }
            // +y axis: positive speed turns a roller's underside backward, pulling pieces in
            let dd = drive(r, ids, "Intake rollers", motor, 1, *ratio, DriveTarget::Shaft { shaft: sh }, Control::Voltage, 40.0);
            new_bindings.extend(roller_bindings(kind, dd));
            m.pickup = Some(Pickup { quat: math::QI, link: l, center: math::add(c0, [0.06, 0.0, -height / 2.0 + 0.06]), size: [0.24, *width, 0.2], acquire_time: 0.15, drive: Some(dd), pieces: vec![] });
            m.holders.push(Holder { name: "In the intake".into(), link: l, pose: Pose::at(math::add(r1, [-0.08, 0.0, 0.05])), release: Release::Place { eject: 1.5 } });
        }
        Params::Claw { width, gap, depth, open_plates, wheel, motor, ratio, mass } => {
            m.color = "#d65a8a".into();
            let (rr, ww) = wheel_size(wheel);
            let mut shapes = vec![bx("back plate", math::add(base, [0.005, 0.0, 0.0]), [0.01, *width, gap + 2.0 * rr], "#8e3b5c")];
            for (name, y) in [("left", width / 2.0 + 0.01), ("right", -width / 2.0 - 0.01)] {
                if *open_plates {
                    for (edge, z) in [("top", gap / 2. + rr), ("bottom", -gap / 2. - rr)] {
                        shapes.push(bx(&format!("{name} {edge} rail"), math::add(base,[depth/2.,y,z]), [*depth,0.006,0.018],"#d65a8a"));
                    }
                } else {
                    shapes.push(bx(&format!("{name} plate"), math::add(base,[depth/2.,y,0.]), [*depth,0.006,gap + 2.*rr + 0.04],"#d65a8a"));
                }
            }
            let l = link(r, ids, "Claw", shapes, *mass, "#d65a8a");
            joint(r, ids, "Claw mount", JointKind::Fixed, parent, l, base, [0.0, 0.0, 1.0], None, 0.0);
            m.links.push(l);
            let sh = shaft(r, ids, "Claw rollers", l, 2e-4);
            let mouth = math::add(base, [depth * 0.75, 0.0, 0.0]);
            let n = ((width / (ww + 0.02)).floor() as u32).clamp(1, 6);
            rollers(r, ids, "Top roller", sh, math::add(mouth, [0.0, 0.0, gap / 2.0 + rr]), [0.0, 1.0, 0.0], *width, wheel, n, ww);
            let bottom_start = r.rollers.len();
            rollers(r, ids, "Bottom roller", sh, math::add(mouth, [0.0, 0.0, -gap / 2.0 - rr]), [0.0, 1.0, 0.0], *width, wheel, n, ww);
            // the bottom roller turns the other way on the same belt
            for x in &mut r.rollers[bottom_start..] { x.ratio = -1.0; }
            let d = drive(r, ids, "Claw rollers", motor, 1, *ratio, DriveTarget::Shaft { shaft: sh }, Control::Voltage, 40.0);
            new_bindings.extend(roller_bindings(kind, d));
            m.pickup = Some(Pickup { quat: math::QI, link: l, center: math::add(base, [depth + 0.05, 0.0, 0.0]), size: [0.15, *width, *gap + 0.04], acquire_time: 0.1, drive: Some(d), pieces: vec![] });
            m.holders.push(Holder { name: "In the claw".into(), link: l, pose: Pose::at(math::add(base, [depth * 0.5, 0.0, 0.0])), release: Release::Place { eject: 1.0 } });
        }
        Params::Shooter { wheel, width, motor, motors, ratio, hood_deg, mass, efficiency } => {
            m.color = "#c94f4f".into();
            let (rr, ww) = wheel_size(wheel);
            let a = hood_deg * DEG;
            let hood = Shape { name: "hood".into(), kind: ShapeKind::Box { size: [0.25, *width, 0.006] },
                pose: Pose::new(math::add(base, [0.0, 0.0, rr + 0.03]), axis_angle([0.0, -1.0, 0.0], a)), color: Some("#6b6b6b".into()), role: ShapeRole::Guide };
            let l = link(r, ids, "Shooter", vec![hood,
                bx("left plate", math::add(base, [0.0, width / 2.0 + 0.01, 0.0]), [0.25, 0.006, 0.25], "#c94f4f"),
                bx("right plate", math::add(base, [0.0, -width / 2.0 - 0.01, 0.0]), [0.25, 0.006, 0.25], "#c94f4f")], *mass, "#c94f4f");
            joint(r, ids, "Shooter mount", JointKind::Fixed, parent, l, base, [0.0, 0.0, 1.0], None, 0.0);
            m.links.push(l);
            let sh = shaft(r, ids, "Flywheel", l, 2.5e-3);
            let n = ((width / (ww + 0.01)).floor() as u32).clamp(1, 6);
            rollers(r, ids, "Flywheel", sh, base, [0.0, 1.0, 0.0], *width, wheel, n, ww);
            let d = drive(r, ids, "Flywheel motors", motor, *motors, *ratio, DriveTarget::Shaft { shaft: sh }, Control::Velocity { kp: 0.05, ki: 0.0, ks: 0.15, kv: 0.0 }, 60.0);
            new_bindings.extend(roller_bindings(kind, d));
            m.holders.push(Holder { name: "Ready to shoot".into(), link: l,
                pose: Pose::new(math::add(base, [-0.06, 0.0, rr + 0.02]), axis_angle([0.0, -1.0, 0.0], a)), release: Release::Launch { shaft: sh, efficiency: *efficiency } });
        }
        Params::Turret { radius, motor, ratio, mass, range_deg } => {
            m.color = "#5aa7b3".into();
            let ring = Shape { name: "turntable".into(), kind: ShapeKind::Cylinder { radius: *radius, length: 0.03 }, pose: Pose::at(math::add(base, [0.0, 0.0, 0.015])), color: Some("#5aa7b3".into()), role: ShapeRole::Body };
            let l = link(r, ids, "Turret", vec![ring], *mass, "#5aa7b3");
            let half = range_deg / 2.0 * DEG;
            let j = joint(r, ids, "Turret turn", JointKind::Hinge, parent, l, base, [0.0, 0.0, 1.0], Some([-half, half]), 0.0);
            m.links.push(l);
            let d = drive(r, ids, "Turret motor", motor, 1, *ratio, DriveTarget::Joint { joint: j, spool_radius: 0.0 }, Control::Ideal, 40.0);
            new_presets.push(("Turret forward".into(), d, 0.0));
        }
        Params::Climber { length, motor, motors, ratio, mass } => {
            m.color = "#8c7a5b".into();
            let l = link(r, ids, "Climber", vec![bx("climber arm", math::add(base, [0.0, 0.0, length / 2.0]), [0.05, 0.05, *length], "#8c7a5b")], *mass, "#8c7a5b");
            let j = joint(r, ids, "Climber pivot", JointKind::Hinge, parent, l, base, [0.0, -1.0, 0.0], Some([-100.0 * DEG, 10.0 * DEG]), 0.0);
            m.links.push(l);
            let d = drive(r, ids, "Climber winch", motor, *motors, *ratio, DriveTarget::Joint { joint: j, spool_radius: 0.0 }, Control::Ideal, 80.0);
            new_presets.push(("Climber stow".into(), d, 0.0));
            new_presets.push(("Climber out".into(), d, -90.0 * DEG));
        }
    }
    for link in &mut r.links[first_link..] {
        for shape in &mut link.shapes { shape.pose = placement.mul(&shape.pose); }
    }
    for joint in &mut r.joints[first_joint..] {
        joint.anchor = placement.apply(joint.anchor);
        joint.axis = placement.rotate(joint.axis);
    }
    for roller in &mut r.rollers[first_roller..] {
        roller.center = placement.apply(roller.center);
        roller.axis = placement.rotate(roller.axis);
    }
    for holder in &mut m.holders { holder.pose = placement.mul(&holder.pose); }
    if let Some(pickup) = &mut m.pickup {
        pickup.center = placement.apply(pickup.center);
        pickup.quat = placement.quat;
    }
    m.template = Some(t);
    r.mechanisms.push(m);
    // presets and bindings are added only the first time (a rebuild keeps the owner's own)
    let existing: Vec<String> = r.controls.presets.iter().map(|p| p.name.clone()).collect();
    let first_new_preset = r.controls.presets.len();
    for (name, d, v) in new_presets {
        if existing.contains(&name) { continue; }
        let pid = r.id();
        r.controls.presets.push(Preset { reef_gap: crate::default_reef_gap(), id: pid, name, targets: vec![PresetTarget { drive: d, value: v }] });
    }
    for b in new_bindings {
        if !r.controls.bindings.iter().any(|x| x.button == b.button) { r.controls.bindings.push(b); }
    }
    assign_new_preset_buttons(r, first_new_preset);
    Ok(())
}

/// Operator actions supplied by a template, including actions whose preferred button is already in use.
pub fn roller_bindings(kind: MechKind, drive: Id) -> impl Iterator<Item = Binding> {
    let commands: &[(Button, f64)] = match kind {
        MechKind::Intake => &[(Button::RT,10.0),(Button::LB,-8.0)],
        MechKind::Claw => &[(Button::RB,8.0),(Button::LT,-10.0)],
        MechKind::Shooter => &[(Button::RT,400.0)],
        _ => &[],
    };
    commands.iter().map(move |&(button,value)| Binding { button, action: Action::Run { drive, value, until: None } })
}

/// Gives the first presets the face buttons and the D-pad, where those are free.
pub fn assign_preset_buttons(r: &mut Robot) { assign_new_preset_buttons(r, 0); }

/// A playable REEFSCAPE starter with clearance above L4 and a separate seating height.
pub fn upright_reef_example() -> Project {
    let mut p = Project::new("Upright CORAL scorer");
    p.archetype = true;
    let lift = add(&mut p.robot, Template::elevator_default()).unwrap();
    let mut claw = Template::claw_default();
    claw.mount.on = Some(lift);
    claw.mount.offset = [0.48, 0., 0.20];
    claw.upright_coral();
    let claw = add(&mut p.robot, claw).unwrap();
    let rollers = p.robot.mechanism(claw).unwrap().pickup.as_ref().unwrap().drive.unwrap();
    p.robot.controls.roller_hold_amps.insert(rollers, 8.0);
    for position in &mut p.robot.controls.presets {
        position.reef_gap = 0.14;
        match position.name.as_str() {
            "Elevator down" => { p.robot.controls.start_position = Some(position.id); position.name = "Receive CORAL".into(); }
            "Elevator mid" => { position.targets[0].value = 0.625; position.name = "Seat L4".into(); }
            "Elevator up" => position.name = "Clear L4".into(),
            _ => {}
        }
    }
    p
}

fn assign_new_preset_buttons(r: &mut Robot, start: usize) {
    let order = [Button::A, Button::B, Button::X, Button::Y, Button::Up, Button::Down, Button::Left, Button::Right];
    for p in &r.controls.presets[start..] {
        if r.controls.bindings.iter().any(|b| matches!(b.action, Action::Preset { preset } if preset == p.id)) { continue; }
        if let Some(btn) = order.iter().find(|b| !r.controls.bindings.iter().any(|x| x.button == **b)) {
            r.controls.bindings.push(Binding { button: *btn, action: Action::Preset { preset: p.id } });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mount_rotation_carries_children_joints_rollers_and_sensors() {
        let mut p = Project::new("Angled elevator");
        let r = &mut p.robot;
        let mut elevator = Template::elevator_default();
        let pivot = placement_anchor(r, &elevator);
        let carrier = add(r, elevator.clone()).unwrap();
        let mut claw = Template::claw_default();
        claw.mount.on = Some(carrier);
        claw.mount.offset = [0.08, 0.14, 0.03];
        claw.mount.rotation_deg = [0.0, 12.0, 90.0];
        let child = add(r, claw).unwrap();
        let link = r.mechanism(child).unwrap().links[0];
        let beam = r.link(link).unwrap().shapes[0].pose.pos;
        r.sensors.push(Sensor::BeamBreak { name: "Mouth".into(), link, from: beam, to: math::add(beam, [0.03, 0.0, 0.0]) });
        let before = r.clone();
        elevator.mount.rotation_deg = [18.0, -30.0, 65.0];
        let turn = math::euler_to_quat(elevator.mount.rotation_deg.map(f64::to_radians));
        let rotation = Pose::new(pivot, turn).mul(&Pose::at(math::neg(pivot)));
        rebuild(r, carrier, elevator).unwrap();
        let near = |a, b| assert!(math::len(math::sub(a, b)) < 1e-9, "{a:?} != {b:?}");
        for joint in &before.joints {
            let tilted = r.joint(joint.id).unwrap();
            near(tilted.anchor, rotation.apply(joint.anchor));
            near(tilted.axis, rotation.rotate(joint.axis));
        }
        for old in &before.rollers {
            let new = r.roller(old.id).unwrap();
            near(new.center, rotation.apply(old.center));
            near(new.axis, rotation.rotate(old.axis));
        }
        let shape = &r.link(link).unwrap().shapes[0];
        near(shape.pose.pos, rotation.apply(beam));
        let Sensor::BeamBreak { from, .. } = r.sensors[0] else { panic!() };
        near(from, shape.pose.pos);
        assert_eq!(r.controls, before.controls);
        let before_detach = shape.pose;
        let mut saved = Project::from_json(&p.to_json()).unwrap();
        saved.robot.remove_mechanism(carrier);
        let t = saved.robot.mechanism(child).unwrap().template.clone().unwrap();
        rebuild(&mut saved.robot, child, t).unwrap();
        let after = saved.robot.link(link).unwrap().shapes[0].pose;
        near(after.pos, before_detach.pos);
        near(after.rotate([1.0, 0.0, 0.0]), before_detach.rotate([1.0, 0.0, 0.0]));
    }

    #[test]
    fn ground_intake_turns_about_its_deploy_pivot() {
        let mut r = Robot::new("Ground intake");
        let mut t = Template::intake_default();
        let pivot = placement_anchor(&r, &t);
        let id = add(&mut r, t.clone()).unwrap();
        let centre = r.rollers[0].center;
        t.mount.rotation_deg[1] = 25.0;
        rebuild(&mut r, id, t.clone()).unwrap();
        assert_eq!(placement_anchor(&r, &t), pivot);
        let joint = r.joint_of(r.mechanism(id).unwrap().links[0]).unwrap();
        assert!(math::len(math::sub(joint.anchor, pivot)) < 1e-9);
        let direction = math::qrot(axis_angle([0.0, 1.0, 0.0], 25.0 * DEG), math::sub(centre, pivot));
        assert!(math::len(math::sub(r.rollers[0].center, math::add(pivot, direction))) < 1e-9);
    }

    #[test]
    fn elevator_with_claw_rebuilds_keeping_ids() {
        let mut r = Robot::new("t");
        let e = add(&mut r, Template::elevator_default()).unwrap();
        let mut claw = Template::claw_default();
        claw.mount.on = Some(e);
        let c = add(&mut r, claw).unwrap();
        let claw_links = r.mechanism(c).unwrap().links.clone();
        let drives_before: Vec<Id> = r.drives.iter().map(|d| d.id).collect();
        let n_presets = r.controls.presets.len();
        // three stages instead of two: one more link, the same drive id
        let mut t = r.mechanism(e).unwrap().template.clone().unwrap();
        if let Params::Elevator { stages, .. } = &mut t.params { *stages = 3; }
        rebuild(&mut r, e, t).unwrap();
        assert_eq!(r.mechanism(e).unwrap().links.len(), 4);
        assert_eq!(r.mechanism(c).unwrap().links, claw_links);
        for d in drives_before { assert!(r.drive(d).is_some(), "drive {d} kept"); }
        assert_eq!(r.controls.presets.len(), n_presets);
        // the claw rides the new carriage
        let carriage = *r.mechanism(e).unwrap().links.last().unwrap();
        assert_eq!(r.joint_of(claw_links[0]).unwrap().parent, carriage);
        // stage joints follow the first
        let followers = r.joints.iter().filter(|j| j.follows.is_some()).count();
        assert_eq!(followers, 2);
        assert!(crate::validate::issues(&r, &library::Library::builtin()).iter().all(|i| i.severity != crate::validate::Severity::Error));
    }

    /// Ticking "Pivots out" adds a deploy joint and motor ahead of the rollers. Each part keeps
    /// the id of its role, so the triggers still run the rollers; the owner's edits to the rollers
    /// (a new name, a current limit, coast) and to the intake (its mass) survive; and the new
    /// pivot gets its "out" and "in" presets. Unticking it takes them away again.
    #[test]
    fn pivots_out_keeps_roles_edits_and_bindings() {
        let mut r = Robot::new("t");
        let i = add(&mut r, Template::intake_default()).unwrap();
        let rollers = r.drives.iter().find(|d| d.name == "Intake rollers").unwrap().id;
        let runs = |r: &Robot| r.controls.bindings.iter().filter_map(|b| match b.action { Action::Run { drive, .. } => Some((b.button, drive)), _ => None }).collect::<Vec<_>>();
        let before = runs(&r);
        assert!(!before.is_empty() && before.iter().all(|(_, d)| *d == rollers));
        // the owner's own edits, in the inspector
        let d = r.drives.iter_mut().find(|d| d.id == rollers).unwrap();
        d.name = "Rollers".into();
        d.stator_limit = 25.0;
        d.brake = false;
        let body = r.mechanism(i).unwrap().links[0];
        r.links.iter_mut().find(|l| l.id == body).unwrap().mass = Some(2.5);
        let mut t = r.mechanism(i).unwrap().template.clone().unwrap();
        let Params::Intake { deploy, .. } = &mut t.params else { panic!() };
        *deploy = true;
        rebuild(&mut r, i, t.clone()).unwrap();
        let d = r.drive(rollers).expect("the rollers keep their drive's id");
        assert!(matches!(d.target, DriveTarget::Shaft { .. }), "and it still drives the rollers");
        assert_eq!((d.name.as_str(), d.stator_limit, d.brake), ("Rollers", 25.0, false), "the owner's edits survive");
        assert_eq!(runs(&r), before, "the triggers still run the rollers");
        assert_eq!(r.links.iter().find(|l| l.id == body).unwrap().mass, Some(2.5));
        let deploy_motor = r.drives.iter().find(|d| d.name == "Intake deploy motor").unwrap().id;
        assert_ne!(deploy_motor, rollers);
        let out = r.controls.presets.iter().find(|p| p.name == "Intake out").expect("the new pivot's presets");
        assert_eq!(out.targets[0].drive, deploy_motor);
        // and back
        let Params::Intake { deploy, .. } = &mut t.params else { panic!() };
        *deploy = false;
        rebuild(&mut r, i, t).unwrap();
        assert!(r.drive(deploy_motor).is_none());
        assert!(!r.controls.presets.iter().any(|p| p.name == "Intake out"), "presets for a pivot that's gone go with it");
        assert!(r.controls.bindings.iter().all(|b| !matches!(b.action, Action::Preset { preset } if !r.controls.presets.iter().any(|p| p.id == preset))));
        assert_eq!(runs(&r), before);
        assert_eq!(r.drive(rollers).unwrap().stator_limit, 25.0);
    }

    /// A part the owner deleted comes back on a rebuild (as it always did), without doubling up
    /// the parts that stayed.
    #[test]
    fn a_deleted_roller_comes_back_once() {
        let mut r = Robot::new("t");
        let i = add(&mut r, Template::intake_default()).unwrap();
        let n = r.rollers.len();
        assert!(n >= 2);
        let gone = r.rollers.remove(0);
        let mut t = r.mechanism(i).unwrap().template.clone().unwrap();
        let Params::Intake { ratio, .. } = &mut t.params else { panic!() };
        *ratio += 1.0;
        rebuild(&mut r, i, t).unwrap();
        assert_eq!(r.rollers.len(), n);
        let mut names: Vec<&str> = r.rollers.iter().map(|x| x.name.as_str()).collect();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), n, "one of each");
        assert!(r.rollers.iter().any(|x| x.name == gone.name));
    }

    /// One tuned gain keeps that gain, not the whole controller: here the template's numbers stay
    /// in the fields beside it.
    #[test]
    fn a_tuned_gain_merges_by_field() {
        let o = Control::Position { kp: 40.0, ki: 0.0, kd: 0.0, ks: 0.0, kg: 0.5, kv: 0.0, cruise: 0.0, accel: 0.0 };
        let b = Control::Position { kp: 10.0, ki: 0.0, kd: 0.0, ks: 0.0, kg: 0.5, kv: 0.0, cruise: 0.0, accel: 0.0 };
        let t = Control::Position { kp: 10.0, ki: 0.0, kd: 0.0, ks: 0.0, kg: 0.8, kv: 0.0, cruise: 0.0, accel: 0.0 };
        let Control::Position { kp, kg, .. } = merged(&o, &b, &t, &[]) else { panic!() };
        assert_eq!((kp, kg), (40.0, 0.8));
        // a change of kind is taken whole
        assert_eq!(merged(&o, &b, &Control::Ideal, &[]), o);
        assert_eq!(merged(&b, &b, &Control::Ideal, &[]), Control::Ideal);
    }

    /// A longer frame moves the intake out with the bumper, and keeps the owner's edits: the base
    /// is what the template made on the old frame, not the new one.
    #[test]
    fn a_new_frame_moves_mechanisms_and_keeps_edits() {
        let mut r = Robot::new("t");
        add(&mut r, Template::intake_default()).unwrap();
        let front = |r: &Robot| r.rollers.iter().map(|x| x.center[0]).fold(f64::MIN, f64::max);
        let x0 = front(&r);
        r.drives[0].stator_limit = 22.0;
        let before = r.clone();
        r.frame.length += 0.2;
        rebuild_all(&mut r, &before).unwrap();
        assert!((front(&r) - x0 - 0.1).abs() < 1e-6, "the intake moved out with the frame's front: {} -> {}", x0, front(&r));
        assert_eq!(r.drives[0].stator_limit, 22.0);
    }

    /// A template change still reaches the fields the owner left alone: a taller elevator's stage
    /// joints get the new travel, while the owner's tuned gains on its motor stay.
    #[test]
    fn a_rebuild_takes_new_numbers_where_the_owner_left_them() {
        let mut r = Robot::new("t");
        let e = add(&mut r, Template::elevator_default()).unwrap();
        let motor = r.drives[0].id;
        let tuned = Control::Position { kp: 40.0, ki: 0.0, kd: 1.0, ks: 0.1, kg: 0.4, kv: 2.0, cruise: 2.0, accel: 6.0 };
        r.drives[0].control = tuned.clone();
        let top = |r: &Robot| r.joints.iter().filter_map(|j| j.range).map(|x| x[1]).fold(0.0, f64::max);
        let before = top(&r);
        let mut t = r.mechanism(e).unwrap().template.clone().unwrap();
        let Params::Elevator { travel, .. } = &mut t.params else { panic!() };
        *travel += 0.2;
        rebuild(&mut r, e, t).unwrap();
        assert!(top(&r) > before + 0.05, "the new travel reached the joints");
        assert_eq!(r.drive(motor).unwrap().control, tuned, "the tuned gains stay");
    }

    #[test]
    fn remove_takes_everything() {
        let mut r = Robot::new("t");
        let i = add(&mut r, Template::intake_default()).unwrap();
        assert!(!r.rollers.is_empty());
        r.remove_mechanism(i);
        assert!(r.rollers.is_empty() && r.shafts.is_empty() && r.drives.is_empty() && r.links.len() == 1);
    }

    #[test]
    fn moving_and_removing_a_carrier_keeps_a_valid_assembly() {
        let mut r = Robot::new("Layout");
        let e = add(&mut r, Template::elevator_default()).unwrap();
        let mut claw = Template::claw_default();
        claw.mount.on = Some(e);
        let c = add(&mut r, claw).unwrap();
        let before = r.clone();
        let mut elevator = r.mechanism(e).unwrap().template.clone().unwrap();
        elevator.mount.on = Some(c);
        assert!(rebuild(&mut r, e, elevator).is_err());
        assert_eq!(r, before);

        let mut elevator = r.mechanism(e).unwrap().template.clone().unwrap();
        if let Params::Elevator { travel, .. } = &mut elevator.params { *travel = 1.0; }
        r.controls.presets.iter_mut().find(|p| p.name == "Elevator mid").unwrap().targets[0].value = 0.123;
        rebuild(&mut r, e, elevator).unwrap();
        assert_eq!(r.controls.presets.iter().find(|p| p.name == "Elevator up").unwrap().targets[0].value, 0.5);
        assert_eq!(r.controls.presets.iter().find(|p| p.name == "Elevator mid").unwrap().targets[0].value, 0.123);

        let old_position = mount_point(&r, &r.mechanism(c).unwrap().template.as_ref().unwrap().mount);
        r.remove_mechanism(e);
        let claw = r.mechanism(c).unwrap();
        let mount = &claw.template.as_ref().unwrap().mount;
        assert_eq!(mount.on, None);
        assert_eq!(mount_point(&r, mount), old_position);
        assert_eq!(r.joint_of(claw.links[0]).unwrap().parent, CHASSIS);
        assert!(r.controls.presets.iter().all(|p| !p.name.starts_with("Elevator")));
    }
}
