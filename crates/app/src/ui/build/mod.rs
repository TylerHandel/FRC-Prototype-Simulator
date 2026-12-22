//! Build: one place to design a robot, teach its positions and drive it. On the left, what's on it
//! and what to add; in the middle, the robot from the side, from the top or live; on the right, the
//! thing you clicked.
mod add;
mod best;
mod checks;
mod controls;
mod drawing;
mod jobs;
mod settings;
mod wheel_profile;

pub(super) use add::{add_suggested, left};
pub(super) use checks::bottom;
pub(super) use drawing::portrait;
pub use jobs::Jobs;
pub(super) use settings::right;

use bevy_egui::egui::{self, RichText, Ui};
use library::units::Kind;
use model::templates::{self, Params, Template};
use model::{Id, MechKind, Robot};

use super::widgets::*;
use crate::simrun::{Msg, Sim};
use crate::state::{AppState, Selection};
use add::Layer;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum View {
    #[default]
    Side,
    Top,
    /// the simulation, on the carpet
    Live,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Task {
    #[default]
    Layout,
    Controls,
    Drive,
}

/// How the drawing holds the robot.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Preview {
    #[default]
    Start,
    /// at a saved position
    Position(Id),
    Stowed,
    Deployed,
}

impl Preview {
    fn label(self, r: &Robot) -> String {
        match self {
            Self::Start => "Starting position".into(),
            Self::Position(id) => r.controls.presets.iter().find(|p| p.id == id).map_or("Starting position".into(), |p| p.name.clone()),
            Self::Stowed => "Everything in".into(),
            Self::Deployed => "Everything out".into(),
        }
    }
}

#[derive(Default)]
pub struct Assembly {
    task: Task,
    view: View,
    layer: Layer,
    free_placement: bool,
    preset: Option<Id>,
    operator_action: Option<model::Action>,
    preview: Preview,
    season: String,
    check: Option<checks::Check>,
    outline_hidden: bool,
    bumper_gap: f64,
    /// the piece things are sized for, of these
    fit_piece: String,
    pieces: Vec<String>,
    tube: sim::world::TubeOrientation,
    open_carpet: bool,
    overview: bool,
    /// a robot to show faintly over this one: what a way would add
    ghost: Option<(Robot, Vec<Id>)>,
    /// lines drawn in the drawing become panels
    draw: bool,
    best: Option<best::Search>,
}

impl Assembly {
    /// How a project opens: drawn from the side, or live if it came from CAD and can't be drawn well.
    pub fn for_project(p: &model::Project) -> Self {
        let cad = p.robot.mechanisms.iter().any(|m| m.template.is_none()) || p.robot.links.iter().any(|l| !l.parts.is_empty());
        Self { view: if cad { View::Live } else { View::Side }, ..Default::default() }
    }
    pub fn open_design(&mut self) { self.task = Task::Layout; }
    pub fn open_controls(&mut self) { self.task = Task::Controls; }
    pub fn open_drive(&mut self) { self.task = Task::Drive; }
    pub fn editing_layout(&self) -> bool { self.task == Task::Layout }
    pub fn driving(&self) -> bool { self.task == Task::Drive }
    /// The middle shows the simulation, not a drawing.
    pub fn live(&self) -> bool { self.driving() || self.editing_layout() && self.view == View::Live }
    pub fn field_view(&self) -> bool { self.driving() && !self.open_carpet }
    pub fn overview(&self) -> bool { self.field_view() && self.overview }
    pub fn show_field_overview(&mut self) { self.overview = true; }
    pub fn show_size_checks(&mut self) { self.check = Some(checks::Check::Size); }
    /// "side", "top" or "3d"; "jobs", "mechanisms" or "parts"; "draw"
    pub fn show(&mut self, what: &str) {
        match what {
            "side" => self.view = View::Side, "top" => self.view = View::Top, "3d" => self.view = View::Live,
            "jobs" => self.layer = Layer::Jobs, "mechanisms" => self.layer = Layer::Mechanisms, "parts" => self.layer = Layer::Parts, "draw" => { self.layer = Layer::Parts; self.draw = true; }
            _ => {}
        }
    }
    /// What the drawing is drawn from (it's never drawn live).
    fn drawn_from(&self) -> View { if self.view == View::Live { View::Side } else { self.view } }
}

/// The pieces a game is played with, the most common first.
fn pieces_of(g: &sim::game::GamePack) -> Vec<String> {
    let mut out: Vec<String> = vec![];
    for id in g.pieces.iter().map(|p| &p.piece).chain(g.feeders.iter().map(|f| &f.piece)).chain(g.zones.iter().map(|z| &z.piece)) {
        if !out.contains(id) { out.push(id.clone()); }
    }
    out
}

fn sync_season(st: &mut AppState) {
    if st.assembly.season == st.project().game {
        return;
    }
    st.assembly.pieces = st.game(false).map(|g| pieces_of(&g.pack)).unwrap_or_default();
    let lib = &st.lib;
    st.assembly.pieces.retain(|id| lib.piece(id).is_some());
    if st.assembly.pieces.is_empty() { st.assembly.pieces = lib.pieces.iter().map(|p| p.id.clone()).collect(); }
    st.assembly.fit_piece = st.assembly.pieces.first().cloned().unwrap_or_default();
    let robot = &st.project().robot;
    let vertical = robot.rollers.iter().any(|r| r.axis[2].abs() > 0.95 && robot.shaft(r.shaft)
        .and_then(|s| robot.mechanism_of_link(s.link)).is_some_and(|m| m.kind == MechKind::Claw));
    st.assembly.tube = if vertical { sim::world::TubeOrientation::Upright } else { sim::world::TubeOrientation::Crosswise };
    st.assembly.season = st.project().game.clone();
    st.sim_rev = u64::MAX;
}

#[cfg(test)]
mod season_tests {
    use super::*;

    #[test]
    fn changing_season_resets_the_practice_piece_and_undo_restores_the_game() {
        let mut st = AppState::new(Default::default());
        st.doc.project.game = "reefscape-2025".into();
        sync_season(&mut st);
        assert_eq!(st.assembly.fit_piece, "coral-2025");
        st.assembly.fit_piece = "algae-2025".into();
        sync_season(&mut st);
        assert_eq!(st.assembly.fit_piece, "algae-2025");
        st.doc.edit("Change game", |p| p.game = "rebuilt-2026".into());
        test_drive_setup(&mut st);
        assert_eq!(st.assembly.fit_piece, "fuel-2026");
        st.doc.undo();
        test_drive_setup(&mut st);
        assert_eq!(st.assembly.fit_piece, "coral-2025");
    }
}

pub(super) fn test_drive_setup(st: &mut AppState) -> crate::simrun::SceneSetup {
    sync_season(st);
    if st.lib.piece(&st.assembly.fit_piece).is_none() {
        st.assembly.fit_piece = st.lib.pieces.first().map(|p| p.id.clone()).unwrap_or_default();
    }
    let field = if st.assembly.open_carpet { None } else { st.game(false).ok().map(|g| Box::new(g.pack.clone())) };
    crate::simrun::SceneSetup::TestDrive { pieces: st.lib.pieces.clone(), selected: st.assembly.fit_piece.clone(), tube: st.assembly.tube, field }
}

/// Across the top: the three steps, and the game and piece it's all for.
pub fn bar(root: &mut Ui, st: &mut AppState, sim: &Sim) {
    sync_season(st);
    egui::Panel::top("build_steps").show(root, |ui| {
        ui.horizontal_wrapped(|ui| {
            for (n, (task, label, about)) in [
                (Task::Layout, "Design", "What's on it, how big, and where"),
                (Task::Controls, "Controls", "Its positions, and the button for each"),
                (Task::Drive, "Drive", "Try it on the field"),
            ].into_iter().enumerate() {
                if ui.selectable_label(st.assembly.task == task, RichText::new(format!("{}  {label}", n + 1)).size(15.0)).on_hover_text(about).clicked() && st.assembly.task != task {
                    st.assembly.task = task;
                    st.assembly.draw = false;
                    st.doc.seal();
                    if task == Task::Drive { sim.send(Msg::Play(true)); }
                }
            }
            ui.separator();
            if st.games.is_empty() { st.list_games(); }
            let mut id = st.project().game.clone();
            let label = st.games.iter().find(|g| g.0 == id).map_or(id.as_str(), |g| g.1.as_str());
            ui.label("Game");
            egui::ComboBox::from_id_salt("build_game").selected_text(label).show_ui(ui, |ui| {
                for (game, name, _) in &st.games { ui.selectable_value(&mut id, game.clone(), name); }
                if ui.small_button("Reload game packs").clicked() {
                    st.list_games();
                    let _ = st.game(true);
                    st.assembly.season.clear();
                }
            }).response.on_hover_text("Its jobs, size limits, field and pieces");
            if id != st.project().game { st.doc.edit("Change game", |p| p.game = id); }
            sync_season(st);
            if st.assembly.task == Task::Layout {
                ui.label("Piece");
                for id in st.assembly.pieces.clone() {
                    let name = st.lib.piece(&id).map_or(id.clone(), |p| p.name.clone());
                    ui.selectable_value(&mut st.assembly.fit_piece, id, name).on_hover_text("New mechanisms are sized for this piece");
                }
            }
        });
    });
}

fn set_mount(t: &mut Template, parent: Option<Id>) {
    t.mount.on = parent;
    t.mount.offset = if parent.is_some() {
        [0.0; 3]
    } else {
        match t.params.kind() {
            MechKind::Claw | MechKind::Wrist | MechKind::Telescope => [0.1, 0.0, 0.4],
            k => Template::default_for(k).unwrap().mount.offset,
        }
    };
}

fn edit_template(st: &mut AppState, id: Id, t: Template, what: &str) {
    let mut robot = st.project().robot.clone();
    if let Err(e) = templates::rebuild(&mut robot, id, t) {
        st.toast(e.to_string());
        return;
    }
    let m = robot.mechanism(id).unwrap();
    for link in m.links.iter().filter_map(|id| robot.link(*id)) {
        if link.shapes.iter().any(|s| s.kind.extents().iter().any(|n| !n.is_finite() || *n <= 0.0)) {
            st.toast(format!(
                "These dimensions leave no room for {}. Increase its width, height, or length.",
                link.name
            ));
            return;
        }
        if let Some([lo, hi]) = robot.joint_of(link.id).and_then(|j| j.range)
            && lo >= hi
        {
            st.toast("Give the mechanism positive travel between its limits.");
            return;
        }
    }
    st.doc.edit(what, |p| p.robot = robot);
}

/// The middle. Returns the top of what's left for the 3D view.
pub fn center(root: &mut Ui, st: &mut AppState, sim: &Sim) -> f32 {
    if st.assembly.driving() {
        let top = root.available_rect_before_wrap().top();
        if let Ok(shared) = sim.shared.lock() && let Some(err) = &shared.error {
            egui::Area::new("assembly_sim_error".into()).fixed_pos(root.available_rect_before_wrap().left_top()).show(root.ctx(), |ui| { ui.label(RichText::new(err).color(BAD)); });
        }
        return top;
    }
    let live = st.assembly.live();
    let bar = egui::Panel::top("build_view").show(root, |ui| {
        ui.horizontal_wrapped(|ui| views(ui, st));
        // over a drawing, the drawing shows it, with its limits
        if live {
            let poses = drawing::pose_map(&st.project().robot, Preview::Start, None);
            checks::strip(ui, st, &poses, true);
        }
    }).response.rect;
    if live { return bar.bottom(); }
    egui::CentralPanel::default().show(root, |ui| {
        if st.assembly.task == Task::Controls {
            if let Some(p) = controls::selected(st) {
                ui.label(RichText::new(&p.name).strong());
                hint(ui, "Drag a blue handle to teach this position.");
            }
        } else if st.assembly.draw {
            hint(ui, "Drag a line for each panel. It snaps to other panels, the frame and the bumpers; hold Alt to draw freely. Esc stops.");
        } else { hint(ui, "Drag a part to move it. Drag the gold dot to resize."); }
        drawing::show(ui, st);
    });
    bar.bottom()
}

/// Side, top or 3D, the pose shown, and what to compare it with.
fn views(ui: &mut Ui, st: &mut AppState) {
    let design = st.assembly.task == Task::Layout;
    for (view, name) in [(View::Side, "Side"), (View::Top, "Top"), (View::Live, "3D")] {
        if view == View::Live && !design { continue; }
        let on = if design { st.assembly.view == view } else { st.assembly.drawn_from() == view };
        if ui.selectable_label(on, name).clicked() { st.assembly.view = view; if view == View::Live { st.assembly.draw = false; } }
    }
    if st.assembly.live() { return; }
    if design {
        ui.separator();
        let r = &st.doc.project.robot;
        let mut preview = st.assembly.preview;
        ui.label("Show");
        egui::ComboBox::from_id_salt("preview_pose").selected_text(preview.label(r)).show_ui(ui, |ui| {
            let mut pick = |ui: &mut Ui, p: Preview| { ui.selectable_value(&mut preview, p, p.label(r)); };
            pick(ui, Preview::Start);
            for p in &r.controls.presets { pick(ui, Preview::Position(p.id)); }
            pick(ui, Preview::Stowed);
            pick(ui, Preview::Deployed);
        }).response.on_hover_text("The position the robot is drawn in");
        st.assembly.preview = preview;
        ui.separator();
        let mut snap = !st.assembly.free_placement;
        if ui.checkbox(&mut snap, "Snap to mounts").changed() { st.assembly.free_placement = !snap; }
    }
    let reference = st.game(false).ok().and_then(|g| g.pack.design_reference.as_ref()).map(|r| r.name.clone());
    if let Some(name) = reference {
        ui.separator();
        let mut show = !st.assembly.outline_hidden;
        ui.checkbox(&mut show, name).on_hover_text("Compare the robot with the scoring structure at the same scale.");
        st.assembly.outline_hidden = !show;
        if show && design {
            ui.label("Bumper gap").on_hover_text("Distance from the front bumper to the field structure.");
            let unit = st.unit(Kind::Length);
            if num(ui, "bumper_gap", &mut st.assembly.bumper_gap, Kind::Length, unit) { st.assembly.bumper_gap = st.assembly.bumper_gap.max(0.0); }
        }
    }
}
