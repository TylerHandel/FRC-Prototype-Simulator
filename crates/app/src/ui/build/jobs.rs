//! The first layer, "What should it do?": what the game asks of a robot, whether this one does it
//! yet, and ways to do it, each a whole robot that has already been checked.
use std::sync::Arc;

use bevy_egui::egui::{self, RichText, Sense, Ui, vec2};
use library::units::{Kind, format};
use sim::suggest::{Answer, Need, Season, Way};

use super::{AppState, Preview, Selection, View};
use crate::ui::widgets::*;

/// The game read for its jobs, and the robot held against them, each kept until it changes.
#[derive(Default)]
pub struct Jobs {
    season: Option<(u64, Arc<Season>)>,
    answers: Vec<Answer>,
    answered: Option<(u64, u64)>,
    open: Option<Need>,
    ways: Vec<Way>,
    worked: Option<(u64, u64, Need)>,
}

/// The project's game, read for its jobs. None: it has no game pack.
pub(super) fn season(st: &mut AppState) -> Option<Arc<Season>> {
    st.game(false).ok()?;
    if st.jobs.season.as_ref().is_none_or(|s| s.0 != st.game_revision) {
        let pack = st.game.as_ref()?.1.as_ref().ok()?.pack.clone();
        st.jobs.season = Some((st.game_revision, Arc::new(Season::new(&pack, &st.lib))));
    }
    st.jobs.season.as_ref().map(|s| s.1.clone())
}

impl Jobs {
    /// Opens the list at a job, by its place in it.
    pub fn show(st: &mut AppState, i: usize) {
        if let Some(s) = season(st) { st.jobs.open = s.jobs.get(i).map(|j| j.need.clone()); }
    }
}

pub(super) fn show(ui: &mut Ui, st: &mut AppState) {
    let Some(season) = season(st) else {
        hint(ui, "This game has no pack yet, so there are no jobs to pick. Use Mechanisms or Parts.");
        return;
    };
    let now = (st.game_revision, st.doc.revision);
    // not while something is being dragged, which changes the robot every frame
    let busy = ui.input(|i| i.pointer.primary_down());
    if st.jobs.answered != Some(now) && (!busy || st.jobs.answers.len() != season.jobs.len()) {
        let r = &st.doc.project.robot;
        st.jobs.answers = season.jobs.iter().map(|j| season.does(r, &st.lib, &j.need)).collect();
        st.jobs.answered = Some(now);
    }
    let done = st.jobs.answers.iter().filter(|a| a.done).count();
    hint(ui, &format!("What {} asks of a robot. Yours does {done} of {}. Click one to see ways to do it.", season.pack.name, season.jobs.len()));
    let mut group = None;
    for (i, j) in season.jobs.iter().enumerate() {
        if group != Some(j.group) {
            group = Some(j.group);
            ui.add_space(4.0);
            ui.label(RichText::new(j.group.label()).strong());
        }
        let on = st.jobs.open.as_ref() == Some(&j.need);
        if row(ui, &j.title, &j.worth, st.jobs.answers[i].done, on) {
            st.jobs.open = if on { None } else { Some(j.need.clone()) };
            // a job it does already shows how: the position it does it in
            if !on && let Some(p) = st.jobs.answers[i].position { st.assembly.preview = Preview::Position(p); }
        }
        if st.jobs.open.as_ref() == Some(&j.need) {
            egui::Frame::NONE.inner_margin(egui::Margin { left: 18, right: 0, top: 0, bottom: 6 }).show(ui, |ui| open(ui, st, &season, i, busy));
        }
    }
}

/// One job: a mark for whether it's done, its name, and what it's worth.
fn row(ui: &mut Ui, title: &str, worth: &str, done: bool, on: bool) -> bool {
    let (rect, resp) = ui.allocate_exact_size(vec2(ui.available_width(), 24.0), Sense::click());
    let style = ui.style().interact_selectable(&resp, on);
    let paint = ui.painter_at(rect);
    if on || resp.hovered() { paint.rect_filled(rect, 4.0, style.weak_bg_fill); }
    let at = rect.left_center() + vec2(9.0, 0.0);
    if done {
        paint.circle_filled(at, 6.0, GOOD);
        let tick = [at + vec2(-3.0, 0.2), at + vec2(-0.8, 2.6), at + vec2(3.2, -2.4)];
        paint.add(egui::Shape::line(tick.to_vec(), egui::Stroke::new(1.6, egui::Color32::BLACK)));
    } else { paint.circle_stroke(at, 5.5, egui::Stroke::new(1.4, if on { style.text_color() } else { MUTED })); }
    let faint = if on { style.text_color() } else { MUTED };
    let worth = one_line(ui, RichText::new(worth).color(faint).size(11.5), rect.width() * 0.45);
    let right = rect.right_center() - vec2(worth.size().x + 4.0, worth.size().y / 2.0);
    let name = one_line(ui, RichText::new(title).color(style.text_color()), right.x - rect.left() - 28.0);
    paint.galley(rect.left_center() + vec2(22.0, -name.size().y / 2.0), name, style.text_color());
    paint.galley(right, worth, faint);
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, true, title));
    resp.on_hover_cursor(egui::CursorIcon::PointingHand).clicked()
}

fn open(ui: &mut Ui, st: &mut AppState, season: &Season, i: usize, busy: bool) {
    let need = &season.jobs[i].need;
    let answer = st.jobs.answers[i].clone();
    if !answer.says.is_empty() { ui.label(RichText::new(&answer.says).size(12.5).color(if answer.done { GOOD } else { WARN })); }
    if let Some(m) = answer.by.and_then(|id| st.project().robot.mechanism(id)).map(|m| (m.id, m.name.clone()))
        && ui.link(RichText::new(format!("Show {}", m.1)).size(12.5)).clicked() { st.sel = Selection::Mechanism(m.0); }
    if answer.done { return; }
    let now = (st.game_revision, st.doc.revision, need.clone());
    if st.jobs.worked.as_ref() != Some(&now) {
        if busy { return; }
        st.jobs.ways = season.ways(&st.doc.project.robot, &st.lib, need);
        st.jobs.worked = Some(now);
    }
    if st.jobs.ways.is_empty() { hint(ui, &season.no_way(need)); return; }
    let mass = st.unit(Kind::Mass);
    let before = st.project().robot.inspection_mass();
    let mut chosen = None;
    // the drawing shows a way on the robot: the first, or the one the pointer is on
    st.assembly.ghost = st.jobs.ways.first().map(|w| (w.robot.clone(), w.parts.clone()));
    for (k, w) in st.jobs.ways.iter().enumerate() {
        let card = egui::Frame::group(ui.style()).inner_margin(8.0).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label(RichText::new(&w.name).strong());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let add = w.robot.inspection_mass() - before;
                    ui.label(RichText::new(format!("{}{}", if add < 0.0 { "" } else { "+" }, format(add, mass))).color(MUTED).size(12.0)).on_hover_text("What it adds to your robot's weight at inspection");
                });
            });
            if w.open { ui.label(RichText::new("The app can't check that this does the job.").color(WARN).size(12.0)); }
            for x in w.why.iter().filter(|x| x.starts_with("Heavy")) { ui.label(RichText::new(x).color(WARN).size(12.0)); }
            if !w.gives_up.is_empty() { ui.label(RichText::new(format!("Your robot would stop doing: {}", w.gives_up.join(", "))).color(WARN).size(12.0)); }
            let mut why = w.why.iter().filter(|x| !x.starts_with("Heavy"));
            if let Some(x) = why.next() { ui.label(RichText::new(x).size(12.5)); }
            let rest: Vec<&String> = why.collect();
            if !rest.is_empty() { ui.collapsing(RichText::new("Why these numbers").size(12.0), |ui| for x in rest { ui.label(RichText::new(x).size(12.0).color(MUTED)); }); }
            if ui.button("Add this").clicked() { chosen = Some(k); }
        }).response;
        if ui.rect_contains_pointer(card.rect) { st.assembly.ghost = Some((w.robot.clone(), w.parts.clone())); }
    }
    let Some(w) = chosen.map(|k| st.jobs.ways.swap_remove(k)) else { return };
    st.doc.edit(&w.name, |p| p.robot = w.robot);
    if let Some(id) = w.parts.first() { st.sel = Selection::Mechanism(*id); }
    st.jobs.worked = None;
    st.assembly.ghost = None;
    if st.assembly.view == View::Top { st.assembly.view = View::Side; }
    // the job's own position, so what was added is seen doing it
    let position = season.does(&st.doc.project.robot, &st.lib, need).position;
    st.assembly.preview = position.map_or(Preview::Start, Preview::Position);
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy_egui::egui::{Context, Event, PointerButton, Pos2, RawInput, Rect};

    /// Opening a job and pressing its first "Add this" gives a robot that does the job, in one undo step.
    #[test]
    fn a_click_on_a_way_does_the_job() {
        let mut st = AppState::new(Default::default());
        st.doc.edit("Game", |p| p.game = "rebuilt-2026".into());
        st.doc.seal();
        let before = st.project().clone();
        let s = season(&mut st).unwrap();
        let i = s.jobs.iter().position(|j| matches!(j.need, Need::Floor(_))).unwrap();
        Jobs::show(&mut st, i);
        let ctx = Context::default();
        let frame = |st: &mut AppState, events: Vec<Event>| ctx.run_ui(RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(320.0, 2000.0))), events, ..Default::default() }, |ui| show(ui, st));
        frame(&mut st, vec![]);
        let out = frame(&mut st, vec![]);
        let add = out.shapes.iter().find_map(|s| match &s.shape { egui::Shape::Text(t) if t.galley.text() == "Add this" => Some(t.visual_bounding_rect().center()), _ => None }).expect("a way to add");
        let press = |pressed| Event::PointerButton { pos: add, button: PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE };
        frame(&mut st, vec![Event::PointerMoved(add)]);
        assert!(st.assembly.ghost.is_some(), "the drawing shows what it would add");
        frame(&mut st, vec![press(true)]);
        frame(&mut st, vec![press(false)]);
        assert!(s.does(&st.project().robot, &st.lib, &s.jobs[i].need).done);
        assert!(matches!(st.sel, Selection::Mechanism(_)));
        st.doc.undo();
        assert_eq!(st.project(), &before);
    }
}
