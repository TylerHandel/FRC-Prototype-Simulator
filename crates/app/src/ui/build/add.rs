//! The left side: what's on the robot, and the three ways to add to it. Jobs ("what should it
//! do?"), Mechanisms ("which one?") and Parts ("my own"). All three make the same kind of thing.
use bevy_egui::egui::{self, RichText, Sense, Ui, vec2};
use model::templates::{self, Template};
use model::{Fidelity, Id, MechKind, Mechanism, Robot};

use super::{AppState, Selection, Task, View, controls, drawing, jobs};
use crate::ui::widgets::*;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum Layer { #[default] Jobs, Mechanisms, Parts }

/// The catalogue, by what a robot needs it for.
const CATALOGUE: [(&str, &[(MechKind, &str)]); 5] = [
    ("Get pieces", &[
        (MechKind::Intake, "Rollers and a ramp that fold out over the bumper"),
        (MechKind::Claw, "Two rows of rollers that grab and hold a piece"),
    ]),
    ("Move them", &[
        (MechKind::Elevator, "Stages on slides, lifted by a winch"),
        (MechKind::Arm, "Swings on a geared motor"),
        (MechKind::FourBar, "Swings, and keeps what it carries level"),
        (MechKind::Wrist, "A small pivot for the end of an arm or elevator"),
        (MechKind::Telescope, "Slides in and out"),
        (MechKind::Turret, "Turns what's on it"),
    ]),
    ("Store them", &[
        (MechKind::Hopper, "Panels round a powered floor: holds many pieces"),
        (MechKind::Indexer, "A lane of rollers that feeds pieces on, one at a time"),
    ]),
    ("Score", &[(MechKind::Shooter, "A flywheel and a hood that throw pieces")]),
    ("Climb", &[
        (MechKind::Hook, "A sliding hook, and a winch that pulls the robot up"),
        (MechKind::Climber, "A hooked arm that swings down to lift the robot"),
    ]),
];

const PARTS: [(MechKind, &str); 4] = [
    (MechKind::Panel, "A flat sheet: a wall, a floor, a ramp or a guide"),
    (MechKind::Tube, "A length of square tube"),
    (MechKind::Roller, "A shaft of wheels, with or without a motor"),
    (MechKind::Pivot, "A powered hinge for other parts to ride on"),
];

pub fn left(ui: &mut Ui, st: &mut AppState) {
    st.assembly.ghost = None;
    if st.assembly.task == Task::Controls {
        controls::list(ui, st);
        return;
    }
    heading(ui, "Your robot");
    tree(ui, st);
    heading(ui, "Add to it");
    ui.horizontal(|ui| {
        // as wide as their names need, and filling the panel
        let spare = ((ui.available_width() - 188.0) / 3.0).max(4.0);
        ui.spacing_mut().item_spacing.x = 4.0;
        for (layer, name, about) in [
            (Layer::Jobs, "Jobs", "Pick what it should do, and get something that does it"),
            (Layer::Mechanisms, "Mechanisms", "Pick a mechanism, sized for the piece at the top"),
            (Layer::Parts, "Parts", "Panels, tubes, rollers and pivots, to build your own"),
        ] {
            let width = match layer { Layer::Jobs => 40.0, Layer::Mechanisms => 88.0, Layer::Parts => 44.0 } + spare;
            let button = egui::Button::selectable(st.assembly.layer == layer, RichText::new(name).strong()).min_size(vec2(width, 26.0));
            if ui.add(button).on_hover_text(about).clicked() { st.assembly.layer = layer; }
        }
    });
    if st.assembly.layer != Layer::Parts { st.assembly.draw = false; }
    match st.assembly.layer {
        Layer::Jobs => jobs::show(ui, st),
        Layer::Mechanisms => {
            hint(ui, "Click to add, or drag into the drawing.");
            for (group, kinds) in CATALOGUE {
                ui.add_space(2.0);
                ui.label(RichText::new(group).strong());
                for (kind, about) in kinds { tile(ui, st, *kind, about); }
            }
        }
        Layer::Parts => {
            hint(ui, "Build your own. Anything can ride on anything: set it under Mounted on.");
            if ui.add_sized([ui.available_width(), 30.0], egui::Button::new("Draw panels").selected(st.assembly.draw))
                .on_hover_text("Drag lines in the drawing: each one is a panel. From the side it's a ramp or a floor, from the top a standing wall.").clicked() {
                st.assembly.draw ^= true;
                if st.assembly.view == View::Live { st.assembly.view = View::Side; }
            }
            for (kind, about) in PARTS { tile(ui, st, kind, about); }
            hint(ui, "Or take a mechanism apart: select it, then Split into parts.");
        }
    }
}

/// One thing to add: a small picture, its name and what it is.
fn tile(ui: &mut Ui, st: &mut AppState, kind: MechKind, about: &str) {
    let on = suggested(&st.project().robot, &st.sel, kind);
    let (rect, resp) = ui.allocate_exact_size(vec2(ui.available_width(), 42.0), Sense::click_and_drag());
    let style = ui.style().interact(&resp);
    let paint = ui.painter_at(rect);
    paint.rect(rect.shrink(1.0), 4.0, style.weak_bg_fill, style.bg_stroke, egui::StrokeKind::Inside);
    drawing::thumbnail(ui, egui::Rect::from_center_size(rect.left_center() + vec2(25.0, 0.0), vec2(34.0, 32.0)), kind, &st.lib);
    let width = rect.width() - 56.0;
    let name = one_line(ui, RichText::new(kind.label()).color(style.text_color()), width);
    paint.galley(rect.left_top() + vec2(50.0, 4.0), name, style.text_color());
    let about = one_line(ui, RichText::new(about).color(MUTED).size(11.5), width);
    paint.galley(rect.left_top() + vec2(50.0, 23.0), about, MUTED);
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, true, kind.label()));
    if resp.drag_started() && let Some(t) = fresh(st, kind, None) { egui::DragAndDrop::set_payload(ui.ctx(), t); }
    let target = on.and_then(|id| st.project().robot.mechanism(id)).map_or("the chassis".into(), mount_name);
    if resp.on_hover_text(format!("Click to put it on {target}, or drag it where you want it")).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() { add(st, kind, on); }
}

/// The robot as a list: its frame, drivetrain and battery, then each mechanism under what it rides on.
fn tree(ui: &mut Ui, st: &mut AppState) {
    let drive = st.project().robot.drivetrain.as_ref().map_or("None (on the Bench's stand)".into(), |d| st.lib.module(&d.module).map_or(d.module.clone(), |m| m.name.clone()));
    for (sel, name, note) in [(Selection::Robot, "Frame and weight", String::new()), (Selection::Drivetrain, "Drivetrain", drive), (Selection::Electrical, "Battery and wiring", String::new())] {
        ui.horizontal(|ui| {
            if ui.selectable_label(st.sel == sel, name).clicked() { st.sel = sel; }
            ui.add(egui::Label::new(RichText::new(note).color(MUTED).size(11.5)).truncate());
        });
    }
    fn under(ui: &mut Ui, r: &Robot, sel: &mut Selection, on: Option<Id>, depth: usize) {
        for m in r.mechanisms.iter().filter(|m| m.template.as_ref().and_then(|t| t.mount.on) == on) {
            ui.horizontal(|ui| {
                ui.add_space(14.0 * depth as f32);
                let mine = Selection::Mechanism(m.id);
                if ui.selectable_label(*sel == mine, &m.name).clicked() { *sel = mine; }
                if m.template.is_none() { ui.label(RichText::new("from CAD").color(MUTED).size(11.5)); }
                if m.fidelity == Fidelity::Full { ui.label(RichText::new("full physics").color(MUTED).size(11.5)); }
            });
            under(ui, r, sel, Some(m.id), depth + 1);
        }
    }
    under(ui, &st.doc.project.robot, &mut st.sel, None, 0);
    if st.project().robot.mechanisms.is_empty() { hint(ui, "Nothing on it yet."); }
}

pub(super) fn mount_name(m: &Mechanism) -> String {
    let site = match m.kind {
        MechKind::Elevator => "carriage",
        MechKind::Arm | MechKind::Wrist | MechKind::Telescope | MechKind::Climber | MechKind::FourBar => "tip",
        MechKind::Turret => "deck",
        MechKind::Pivot => "hinge",
        _ => return m.name.clone(),
    };
    format!("{} {site}", m.name)
}

/// What a new one would ride on: the selected mechanism if that can carry it, or the only one that can.
fn suggested(r: &Robot, selected: &Selection, kind: MechKind) -> Option<Id> {
    let carries = |m: &Mechanism| match kind {
        MechKind::Claw | MechKind::Wrist | MechKind::Telescope => matches!(m.kind, MechKind::Elevator | MechKind::Arm | MechKind::FourBar | MechKind::Wrist | MechKind::Telescope),
        MechKind::Shooter => m.kind == MechKind::Turret,
        k if k.is_part() => m.kind == MechKind::Pivot,
        _ => false,
    };
    if let Selection::Mechanism(id) = selected && r.mechanism(*id).is_some_and(carries) { return Some(*id); }
    if kind.is_part() { return None; }
    let mut on = r.mechanisms.iter().filter(|m| carries(m));
    let first = on.next()?;
    on.next().is_none().then_some(first.id)
}

/// A new one, sized for the piece and the game where the app knows how.
pub(super) fn fresh(st: &mut AppState, kind: MechKind, on: Option<Id>) -> Option<Template> {
    let season = jobs::season(st);
    let piece = st.assembly.fit_piece.clone();
    if let Some(f) = season.and_then(|s| s.start(kind, on, &piece, &st.doc.project.robot, &st.lib)) { return Some(f.template); }
    let mut t = Template::default_for(kind)?;
    super::set_mount(&mut t, on);
    Some(t)
}

pub(crate) fn add_suggested(st: &mut AppState, kind: MechKind) {
    let on = suggested(&st.project().robot, &st.sel, kind);
    add(st, kind, on);
}

fn add(st: &mut AppState, kind: MechKind, on: Option<Id>) {
    if let Some(t) = fresh(st, kind, on) { add_template(st, t); }
}

pub(super) fn add_template(st: &mut AppState, t: Template) {
    let label = t.params.kind().label();
    let (lib, piece) = (&st.lib, &st.assembly.fit_piece);
    let result = st.doc.edit(&format!("Add {label}"), |p| {
        let id = templates::add(&mut p.robot, t)?;
        let name = templates::free_name(&p.robot, id, label);
        if let Some(m) = p.robot.mechanism_mut(id) { m.name = name; }
        templates::connect(&mut p.robot, id);
        sim::suggest::hand_over(&mut p.robot, lib, piece);
        Ok::<_, anyhow::Error>(id)
    });
    match result {
        Ok(id) => st.sel = Selection::Mechanism(id),
        Err(e) => st.toast(e.to_string()),
    }
}
