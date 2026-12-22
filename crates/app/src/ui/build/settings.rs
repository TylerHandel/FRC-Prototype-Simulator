//! The right side: the thing you clicked. A few plain numbers first, how they fit the game's piece,
//! and everything else under All settings.
use std::sync::Arc;

use bevy_egui::egui::{self, RichText, Ui};
use library::units::{Kind, format};
use model::templates::{self, Params, Template};
use model::{CHASSIS, Fidelity, Id, MechKind, Mechanism, Robot};
use sim::suggest::{self, Fit};

use super::add::mount_name;
use super::{AppState, Selection, Task, best, controls, edit_template, jobs, set_mount, wheel_profile};
use crate::simrun::Sim;
use crate::ui::template_fields::{piece_diameter, template_fields};
use crate::ui::{inspect, widgets::*};

pub fn right(ui: &mut Ui, st: &mut AppState, sim: &Sim) {
    match st.assembly.task {
        Task::Drive => controls::drive_card(ui, st, sim),
        Task::Controls => {
            controls::inspector(ui, st);
            ui.add_space(8.0);
            ui.collapsing("Every button, and stopping on a sensor", |ui| inspect::controls(ui, st));
        }
        Task::Layout => match st.sel {
            Selection::Robot => {
                chassis(ui, st);
                ui.collapsing("All settings", |ui| inspect::show(ui, st, sim));
            }
            Selection::Mechanism(id) if st.project().robot.mechanism(id).is_some_and(|m| m.template.is_some()) => mechanism(ui, st, sim, id),
            _ => inspect::show(ui, st, sim),
        },
    }
}

fn mechanism(ui: &mut Ui, st: &mut AppState, sim: &Sim, id: Id) {
    let Some(m) = st.project().robot.mechanism(id).cloned() else { return };
    let Some(mut t) = m.template.clone() else { return };
    heading(ui, m.kind.label());
    row(ui, "Name", "", |ui| {
        if let Some(name) = text_field(ui, ("mechanism name", id), &m.name, false).filter(|n| !n.trim().is_empty()) {
            st.doc.edit("Rename", |p| {
                let name = templates::free_name(&p.robot, id, name.trim());
                if let Some(m) = p.robot.mechanism_mut(id) { m.name = name; }
            });
        }
    });
    mounted_on(ui, st, &m, &mut t);
    heading(ui, "Size");
    numbers(ui, st, &mut t);
    // a part is where it is: its place and turn are its numbers too
    let mut turned = None;
    if m.kind.is_part() { turned = place(ui, st, id, &mut t); }
    if suggest::can_fit(m.kind) { piece_fit(ui, st, &m, &mut t); }
    if m.kind == MechKind::Intake { best::show(ui, st, id, &mut t); }
    passes_to(ui, st, &m);
    ui.add_space(6.0);
    ui.collapsing("All settings", |ui| {
        let mut fid = m.fidelity;
        row(ui, "Physics", "Concept: a pickup zone takes pieces after a moment. Full: the rollers really squeeze, grip and slip.", |ui| {
            ui.radio_value(&mut fid, Fidelity::Concept, "Concept");
            ui.radio_value(&mut fid, Fidelity::Full, "Full");
        });
        if fid != m.fidelity { st.doc.edit("Physics level", |p| if let Some(m) = p.robot.mechanism_mut(id) { m.fidelity = fid; }); }
        if !m.kind.is_part() { turned = turned.take().or(place(ui, st, id, &mut t)); }
        ui.separator();
        template_fields(ui, st, &mut t);
        if let Params::Intake { wheel, .. } | Params::Claw { wheel, .. } | Params::Shooter { wheel, .. } | Params::Roller { wheel, .. } = &t.params
            && let Some(spec) = st.lib.wheel(wheel) { wheel_profile::show(ui, &st.lib, spec, &mut t.wheel_edits); }
        inspect::motors_and_rollers(ui, st, sim, &m);
    });
    if Some(&t) != m.template.as_ref() { edit_template(st, id, t, turned.as_deref().unwrap_or(&format!("~Change {} {id}", m.name))); }
    ui.separator();
    actions(ui, st, &m);
}

fn mounted_on(ui: &mut Ui, st: &AppState, m: &Mechanism, t: &mut Template) {
    let r = &st.project().robot;
    let before = t.mount.on;
    row(ui, "Mounted on", "What it rides on: when that moves, this moves with it", |ui| {
        egui::ComboBox::from_id_salt("mount").selected_text(before.and_then(|id| r.mechanism(id)).map_or("Chassis".into(), mount_name)).show_ui(ui, |ui| {
            ui.selectable_value(&mut t.mount.on, None, "Chassis");
            for c in r.mechanisms.iter().filter(|c| templates::can_mount(r, m.id, Some(c.id))) { ui.selectable_value(&mut t.mount.on, Some(c.id), mount_name(c)); }
        });
    });
    if t.mount.on != before {
        // a part stays where it is; a mechanism goes to the end of what it now rides on
        if m.kind.is_part() { t.mount = templates::remounted(r, m.template.as_ref().unwrap_or(t), t.mount.on); } else { set_mount(t, t.mount.on); }
    }
}

/// Where it sits and how it's turned. Some: an undo name for a turn, so one drag is one step.
fn place(ui: &mut Ui, st: &mut AppState, id: Id, t: &mut Template) -> Option<String> {
    let len = st.unit(Kind::Length);
    let from = if t.mount.on.is_some() { "From what it's mounted on" } else { "From the middle of the frame, on the floor" };
    for (axis, v) in ["Forward", "Left", "Up"].iter().zip(&mut t.mount.offset) { num_row(ui, axis, from, v, Kind::Length, len); }
    let mut edit = None;
    let mut finished = false;
    ui.push_id(("turn", id), |ui| for (axis, label, help) in [
        (1, "Tilt", "Positive tilts the front down"),
        (2, "Turn", "Positive turns it left"),
        (0, "Roll", "Around the forward axis. 90 stands a panel on its side"),
    ] {
        let resp = row(ui, label, help, |ui| ui.add(egui::DragValue::new(&mut t.mount.rotation_deg[axis]).speed(1.0).suffix("°")));
        if resp.drag_started() { st.doc.seal(); }
        if resp.changed() { edit = Some(format!("~{label} {id}")); }
        finished |= resp.drag_stopped() || resp.lost_focus();
    });
    if finished { st.doc.seal(); }
    edit
}

/// The handful of numbers that say what it is.
fn numbers(ui: &mut Ui, st: &mut AppState, t: &mut Template) {
    let len = st.unit(Kind::Length);
    let upright = matches!(t.params, Params::Claw { .. }) && st.project().game == "reefscape-2025";
    let lib = &st.lib;
    let n = |ui: &mut Ui, label: &str, v: &mut f64| { num_row(ui, label, "", v, Kind::Length, len); };
    let wheels = |ui: &mut Ui, wheel: &mut String, near: f64| { row(ui, "Wheels", "", |ui| wheel_pick(ui, "size_wheel", lib, wheel, near)); };
    match &mut t.params {
        Params::Elevator { height, width, travel, .. } => { n(ui, "Height, all the way down", height); n(ui, "Carriage travel", travel); n(ui, "Width", width); }
        Params::Intake { height, width, wheel, .. } => { n(ui, "Width", width); n(ui, "Roller above the ramp", height); wheels(ui, wheel, 4.0); }
        Params::Claw { depth, width, gap, wheel, .. } => { n(ui, "Width", width); n(ui, "Depth", depth); n(ui, "Gap between rollers", gap); wheels(ui, wheel, 2.0); }
        Params::Arm { length, width, .. } | Params::Wrist { length, width, .. } => { n(ui, "Length", length); n(ui, "Width", width); }
        Params::Telescope { length, travel, .. } => { n(ui, "Length", length); n(ui, "Travel", travel); }
        Params::Turret { radius, .. } => n(ui, "Radius", radius),
        Params::Shooter { width, wheel, gap, .. } => { n(ui, "Width", width); n(ui, "Gap to the hood", gap); wheels(ui, wheel, 4.0); }
        Params::Climber { length, .. } => n(ui, "Length", length),
        Params::FourBar { length, spacing, .. } => { n(ui, "Bar length", length); n(ui, "Between the bars", spacing); }
        Params::Hopper { length, width, height, front, lid, .. } => { n(ui, "Length", length); n(ui, "Width", width); n(ui, "Wall height", height); n(ui, "Front wall height", front); ui.checkbox(lid, "Lid"); }
        Params::Indexer { length, width, gap, .. } => { n(ui, "Length", length); n(ui, "Width", width); n(ui, "Gap", gap); }
        Params::Hook { travel, length, .. } => { n(ui, "Reach up", travel); n(ui, "Length, folded", length); }
        Params::Panel { length, width, thickness, material } => {
            n(ui, "Length", length);
            n(ui, "Width", width);
            n(ui, "Thickness", thickness);
            row(ui, "Material", "", |ui| material_pick(ui, "size_material", lib, material));
        }
        Params::Tube { length, size, material, .. } => { n(ui, "Length", length); n(ui, "Size", size); row(ui, "Material", "", |ui| material_pick(ui, "size_material", lib, material)); }
        Params::Roller { width, wheel, wheels: count, motor, .. } => {
            n(ui, "Width", width);
            wheels(ui, wheel, 2.0);
            row(ui, "How many wheels", "", |ui| ui.add(egui::DragValue::new(count).range(1..=12)));
            let mut driven = !motor.is_empty();
            if ui.checkbox(&mut driven, "Has a motor").on_hover_text("Without one it's an idler: it turns when a piece pushes it").changed() { *motor = if driven { "kraken-x44-foc".into() } else { String::new() }; }
        }
        Params::Pivot { width, min_deg, max_deg, .. } => {
            n(ui, "Width", width);
            for (label, v) in [("Lowest angle", min_deg), ("Highest angle", max_deg)] { row(ui, label, "0 is level and forward; up is positive", |ui| ui.add(egui::DragValue::new(v).speed(1.0).suffix("°"))); }
        }
    }
    if upright && ui.small_button("Set up for upright CORAL").on_hover_text("Turns it on its side to take a pipe standing up, with the ends open for the reef's branch.").clicked() { t.upright_coral(); }
}

/// How it fits the piece at the top, and a button that sizes it, with the reasons.
fn piece_fit(ui: &mut Ui, st: &mut AppState, m: &Mechanism, t: &mut Template) {
    let Some(piece) = st.lib.piece(&st.assembly.fit_piece).cloned() else { return };
    heading(ui, &format!("For {}", piece.name));
    // working it out builds a few robots, so keep it until something changes
    let key = ui.id().with("fit");
    let now = (st.doc.revision, st.game_revision, m.id, piece.id.clone());
    type Kept = ((u64, u64, Id, String), Option<Arc<Fit>>);
    let kept = ui.data(|d| d.get_temp::<Kept>(key)).filter(|k| k.0 == now || ui.input(|i| i.pointer.primary_down()));
    let fit = kept.map(|k| k.1).unwrap_or_else(|| {
        let season = jobs::season(st);
        let fit = suggest::fit(t, &piece.id, &st.doc.project.robot, season.as_ref().map(|s| &s.pack), &st.lib).map(Arc::new);
        ui.data_mut(|d| d.insert_temp(key, (now, fit.clone())));
        fit
    });
    let len = st.unit(Kind::Length);
    let opening = match &t.params {
        Params::Claw { gap, .. } | Params::Shooter { gap, .. } | Params::Indexer { gap, .. } => Some(*gap),
        Params::Intake { height, wheel, .. } => st.lib.wheel(wheel).map(|w| height - w.radius()),
        _ => None,
    };
    let squeeze = opening.map(|o| piece_diameter(&piece) - o);
    if let Some(q) = squeeze {
        let (text, color) = if q > 0.0 { (format!("{} of squeeze", format(q, len)), ui.visuals().text_color()) } else { (format!("Too loose: {} of free space", format(-q, len)), WARN) };
        ui.label(RichText::new(text).color(color)).on_hover_text("The piece's size less the gap it goes through, with nothing bent yet.");
    }
    if piece.id == "coral-2025" && squeeze.is_some_and(|q| q > 0.0) { seat(ui, st, t, piece_diameter(&piece) / 2.0); }
    let Some(fit) = fit else { return };
    if same(&fit.template.params, &t.params) {
        ui.label(RichText::new(format!("Sized for {}.", piece.name)).color(GOOD));
        ui.collapsing("Why these numbers", |ui| for x in &fit.why { ui.label(RichText::new(x).size(12.5)); });
    } else if ui.button(format!("Size it for {}", piece.name)).on_hover_ui(|ui| for x in &fit.why { ui.label(x); }).clicked() { t.params = fit.template.params.clone(); }
}

/// The same numbers, whatever rounding a text box put on them.
fn same(a: &Params, b: &Params) -> bool {
    fn near(a: &serde_json::Value, b: &serde_json::Value) -> bool {
        use serde_json::Value::*;
        match (a, b) {
            (Number(x), Number(y)) => x.as_f64().zip(y.as_f64()).is_some_and(|(x, y)| (x - y).abs() < 1e-4),
            (Object(x), Object(y)) => x.len() == y.len() && x.iter().all(|(k, v)| y.get(k).is_some_and(|w| near(v, w))),
            (Array(x), Array(y)) => x.len() == y.len() && x.iter().zip(y).all(|(v, w)| near(v, w)),
            _ => a == b,
        }
    }
    serde_json::to_value(a).ok().zip(serde_json::to_value(b).ok()).is_some_and(|(a, b)| near(&a, &b))
}

/// Whether a claw lets a pipe go far enough in to sit past its rollers.
fn seat(ui: &mut Ui, st: &AppState, t: &mut Template, pipe: f64) {
    let Params::Claw { depth, wheel, gap, .. } = &mut t.params else { return };
    let Some(w) = st.lib.wheel(wheel) else { return };
    let len = st.unit(Kind::Length);
    let min_mu = ((*gap / 2.0 + w.radius()) / (pipe + w.radius())).clamp(0.001, 1.0).acos().tan();
    let past = 0.75 * *depth - (0.010 + pipe);
    if past < 0.0 {
        ui.label(RichText::new("Too shallow: its back plate stops the pipe before it's past the rollers.").color(WARN));
        let quarter = 0.25 * library::IN;
        let to = ((0.010 + pipe + quarter) / (0.75 * quarter)).ceil() * quarter;
        if ui.button(format!("Make it {} deep", format(to, len))).clicked() { *depth = to; }
    } else {
        ui.label(RichText::new(format!("Seats the pipe {} past the rollers. Pulling one in takes a grip of {min_mu:.2} or more.", format(past, len))).size(12.0).color(MUTED));
    }
}

/// Where its pieces go next.
fn passes_to(ui: &mut Ui, st: &mut AppState, m: &Mechanism) {
    let Some(pass) = &m.pass else { return };
    let r = &st.project().robot;
    let mut to = pass.to;
    let name = |id: Option<Id>| id.and_then(|id| r.mechanism(id)).map_or("Nowhere: it keeps them".to_string(), |m| m.name.clone());
    ui.add_space(4.0);
    row(ui, "Hands pieces to", "In Concept, a piece moves on by itself once there's room", |ui| {
        egui::ComboBox::from_id_salt("passes_to").selected_text(name(to)).show_ui(ui, |ui| {
            ui.selectable_value(&mut to, None, name(None));
            for x in r.mechanisms.iter().filter(|x| x.id != m.id && !x.holders.is_empty()) { ui.selectable_value(&mut to, Some(x.id), &x.name); }
        });
    });
    if to != pass.to { st.doc.edit("Hand pieces on", |p| if let Some(x) = p.robot.mechanism_mut(m.id).and_then(|m| m.pass.as_mut()) { x.to = to; }); }
}

fn actions(ui: &mut Ui, st: &mut AppState, m: &Mechanism) {
    let robot = |st: &mut AppState, what: &str, f: &dyn Fn(&mut Robot) -> anyhow::Result<Id>| match st.doc.edit(what, |p| f(&mut p.robot)) {
        Ok(id) => st.sel = Selection::Mechanism(id),
        Err(e) => st.toast(e.to_string()),
    };
    ui.horizontal_wrapped(|ui| {
        let takes = m.pickup.is_some() || m.kind == MechKind::Roller;
        if takes && ui.button("Try it on the Bench").on_hover_text("Sends pieces at it in full physics, and measures").clicked() {
            let piece = st.assembly.fit_piece.clone();
            st.doc.edit("Try on the Bench", |p| { p.bench.piece = piece; if let Some(m) = p.robot.mechanism_mut(m.id) { m.fidelity = Fidelity::Full; } });
            st.ws = crate::state::Workspace::Bench;
        }
        if ui.button("Duplicate").on_hover_text("A copy, with everything that rides on it").clicked() { robot(st, "Duplicate", &|r| templates::duplicate(r, m.id, false)); }
        let off_centre = m.template.as_ref().is_some_and(|t| t.mount.offset[1].abs() > 0.01);
        if off_centre && ui.button("Mirror").on_hover_text("A copy on the robot's other side").clicked() { robot(st, "Mirror", &|r| templates::duplicate(r, m.id, true)); }
        if templates::can_split(&st.project().robot, m.id) && ui.button("Split into parts").on_hover_text("Turns it into the panels, rollers and pivot it's made of, in the same places, for you to change one by one").clicked() {
            robot(st, "Split into parts", &|r| templates::split(r, m.id)?.first().copied().ok_or_else(|| anyhow::anyhow!("{} has no parts to split into.", m.name)));
        }
        if ui.button(RichText::new("Remove").color(BAD)).on_hover_text("Or press Delete").clicked() {
            st.doc.edit("Remove mechanism", |p| p.robot.remove_mechanism(m.id));
            st.sel = Selection::Robot;
        }
    });
}

fn chassis(ui: &mut Ui, st: &mut AppState) {
    heading(ui, "Frame and weight");
    let mut frame = st.project().robot.frame.clone();
    let len = st.unit(Kind::Length);
    num_row(ui, "Frame length", "Front to back, without bumpers", &mut frame.length, Kind::Length, len);
    num_row(ui, "Frame width", "Side to side, without bumpers", &mut frame.width, Kind::Length, len);
    num_row(ui, "Bumper thickness", "", &mut frame.bumper_thickness, Kind::Length, len);
    if frame != st.project().robot.frame { resize_chassis(st, frame, "Resize chassis"); }
    let r = &st.project().robot;
    let unit = st.unit(Kind::Mass);
    let mut mass = r.link(CHASSIS).map_or(r.frame.chassis_mass, |link| link.mass_or_estimate()) * r.mass_scale();
    if num_row(ui, "Chassis mass", "Everything that isn't a mechanism: drivetrain, battery, electronics and bumpers", &mut mass, Kind::Mass, unit) {
        if mass.is_finite() && mass > 0.0 { st.doc.edit("Change chassis mass", |p| set_chassis_mass(&mut p.robot, mass)); }
        else { st.toast("Enter a chassis mass greater than zero."); }
    }
    crate::ui::weight::show(ui, st, false);
}

fn set_chassis_mass(r: &mut Robot, mass: f64) {
    let calibration = r.mass_scale();
    let Some(link) = r.link_mut(CHASSIS) else { return };
    link.mass = Some(mass / calibration);
    r.frame.chassis_mass = mass / calibration;
    if r.weighed_mass.is_some() { r.weighed_mass = Some(r.mass() * calibration); }
}

pub(super) fn resize_chassis(st: &mut AppState, frame: model::Frame, what: &str) {
    if frame.length <= 0.1 || frame.width <= 0.1 || frame.bumper_thickness <= 0.0 {
        st.toast("Use a frame larger than 100 mm and a positive bumper thickness.");
        return;
    }
    st.doc.edit(what, |p| {
        let before = p.robot.clone();
        let r = &mut p.robot;
        let link = model::chassis_link(&frame);
        if let Some(chassis) = r.link_mut(CHASSIS) { *chassis = link; }
        r.frame = frame;
        let _ = templates::rebuild_all(r, &before);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chassis_mass_survives_reopen_and_reaches_the_test_drive_body() {
        let mut st = AppState::new(Default::default());
        super::super::add_suggested(&mut st, MechKind::Elevator);
        for calibration in [None, Some(1.2)] {
            let mut p = st.project().clone();
            let nominal = p.robot.mass();
            p.robot.weighed_mass = calibration.map(|k| k * nominal);
            let other = (nominal - p.robot.frame.chassis_mass) * p.robot.mass_scale();
            set_chassis_mass(&mut p.robot, 52.0);
            let p = model::Project::from_json(&p.to_json()).unwrap();
            let w = sim::world::World::test_drive(&p, &st.lib, "coral-2025").unwrap();
            let body = w.engine.id(sim::engine::Obj::Body, &format!("l{CHASSIS}")).unwrap();
            assert!((w.engine.body_mass(body) - 52.0).abs() < 0.001);
            assert!((w.engine.subtree_mass(body) - 52.0 - other).abs() < 0.001);
        }
    }

    /// Everything in the catalogue can be shown, whichever is selected, without panicking or editing
    /// the robot by itself.
    #[test]
    fn looking_at_a_mechanism_changes_nothing() {
        let mut st = AppState::new(Default::default());
        for k in MechKind::ALL { super::super::add_suggested(&mut st, k); }
        let sim = Sim::for_tests();
        let ctx = egui::Context::default();
        let before = st.project().clone();
        for m in &before.robot.mechanisms {
            st.sel = Selection::Mechanism(m.id);
            for _ in 0..3 { let _ = ctx.run_ui(Default::default(), |ui| { ui.push_id(m.id, |ui| right(ui, &mut st, &sim)); }); }
            assert!(st.project() == &before, "{} changed by being looked at", m.name);
        }
    }
}
