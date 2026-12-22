//! "Find the best on the Bench": tries wheels and squeezes for an intake in full physics, on
//! another thread, and offers the winners.
use std::sync::{Mutex, mpsc};

use bevy_egui::egui::{self, RichText, Ui};
use library::units::{Kind, format};
use model::Id;
use model::templates::{Params, Template};
use sim::suggest::{self, Tried};

use super::AppState;
use crate::ui::widgets::*;

pub struct Search {
    id: Id,
    piece: String,
    rx: Mutex<mpsc::Receiver<Vec<Tried>>>,
    found: Option<Vec<Tried>>,
}

pub(super) fn show(ui: &mut Ui, st: &mut AppState, id: Id, t: &mut Template) {
    let piece = st.assembly.fit_piece.clone();
    let Some(name) = st.lib.piece(&piece).map(|p| p.name.clone()) else { return };
    if st.assembly.best.as_ref().is_some_and(|b| b.id != id || b.piece != piece) { st.assembly.best = None; }
    let running = st.assembly.best.as_ref().is_some_and(|b| b.found.is_none());
    ui.horizontal(|ui| {
        if ui.add_enabled(!running, egui::Button::new("Find the best on the Bench")).on_hover_text(format!("Tries every soft wheel of this size at four squeezes, driving at {name} at three speeds, in full physics. Takes a few seconds.")).clicked() {
            let (tx, rx) = mpsc::channel();
            let (t, piece, lib) = (t.clone(), piece.clone(), st.lib.clone());
            st.assembly.best = Some(Search { id, piece: piece.clone(), rx: Mutex::new(rx), found: None });
            std::thread::spawn(move || { let _ = tx.send(suggest::best(&t, &piece, &lib)); });
        }
        if running { ui.spinner(); ui.label("Trying them..."); }
    });
    let Some(search) = &mut st.assembly.best else { return };
    if search.found.is_none() {
        let (mut got, ended) = crate::ui::drain(&search.rx);
        search.found = got.pop().or(ended.then(Vec::new));
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
        if search.found.is_none() { return; }
    }
    let Some(found) = search.found.clone() else { return };
    if found.is_empty() { hint(ui, "The Bench run stopped before it finished. Try again."); return; }
    let (len, amps) = (st.unit(Kind::Length), st.unit(Kind::Current));
    let mine = |x: &Tried, t: &Template| matches!((&x.template.params, &t.params), (Params::Intake { wheel: a, height: h, .. }, Params::Intake { wheel: b, height: k, .. }) if a == b && (h - k).abs() < 0.0005);
    // the best of each wheel, three wheels, and what the intake has now
    let mut shown: Vec<&Tried> = vec![];
    for x in &found { if shown.len() < 3 && !shown.iter().any(|y| y.wheel == x.wheel) { shown.push(x); } }
    if let Some(x) = found.iter().find(|x| mine(x, t)) && !shown.iter().any(|y| mine(y, t)) { shown.push(x); }
    for x in shown {
        egui::Frame::group(ui.style()).inner_margin(6.0).show(ui, |ui| {
            ui.set_width(ui.available_width());
            let wheel = st.lib.wheel(&x.wheel).map_or(x.wheel.clone(), |w| w.name.clone());
            ui.label(RichText::new(format!("{wheel}, {} of squeeze", format(x.squeeze, len))).strong());
            let color = if x.took == x.of { GOOD } else { WARN };
            ui.label(RichText::new(format!("Took {} of {}, {:.2} s each, {} on average", x.took, x.of, x.seconds, format(x.amps, amps))).color(color).size(12.5));
            if x.forgives >= 0.99 { ui.label(RichText::new("Still works with the squeeze a quarter inch off either way.").size(12.0).color(MUTED)); }
            if mine(x, t) { ui.label(RichText::new("What it has now").color(MUTED)); }
            else if ui.button("Use this").clicked()
                && let (Params::Intake { wheel: a, height: h, .. }, Params::Intake { wheel: b, height: k, .. }) = (&x.template.params, &mut t.params) { *b = a.clone(); *k = *h; }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::super::{AppState, Selection, add_suggested};
    use super::*;
    use bevy_egui::egui::{Context, Event, PointerButton, Pos2, RawInput, Rect, vec2};
    use model::MechKind;

    /// Pressing the button runs the Bench in the background and offers setups that took every piece;
    /// "Use this" puts one on the intake.
    #[test]
    fn the_best_setup_is_found_and_used() {
        let mut st = AppState::new(Default::default());
        st.assembly.fit_piece = "fuel-2026".into();
        add_suggested(&mut st, MechKind::Intake);
        let Selection::Mechanism(id) = st.sel else { panic!() };
        let ctx = Context::default();
        let mut t = st.project().robot.mechanism(id).unwrap().template.clone().unwrap();
        let frame = |st: &mut AppState, t: &mut Template, events: Vec<Event>| ctx.run_ui(RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(360.0, 900.0))), events, ..Default::default() }, |ui| show(ui, st, id, t));
        let find = |out: &egui::FullOutput, text: &str| out.shapes.iter().find_map(|s| match &s.shape { egui::Shape::Text(x) if x.galley.text() == text => Some(x.visual_bounding_rect().center()), _ => None });
        let click = |st: &mut AppState, t: &mut Template, at: Pos2| for pressed in [true, false] { frame(st, t, vec![Event::PointerMoved(at), Event::PointerButton { pos: at, button: PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE }]); };
        frame(&mut st, &mut t, vec![]);
        let button = find(&frame(&mut st, &mut t, vec![]), "Find the best on the Bench").unwrap();
        click(&mut st, &mut t, button);
        let t0 = std::time::Instant::now();
        let usable = loop {
            let out = frame(&mut st, &mut t, vec![]);
            if st.assembly.best.as_ref().unwrap().found.is_some() { break find(&frame(&mut st, &mut t, vec![]), "Use this").or(find(&out, "Use this")).expect("a setup to use"); }
            assert!(t0.elapsed().as_secs() < 120, "the search never ended");
            std::thread::sleep(std::time::Duration::from_millis(20));
        };
        let first = st.assembly.best.as_ref().unwrap().found.as_ref().unwrap()[0].clone();
        assert_eq!(first.took, first.of);
        let before = t.clone();
        click(&mut st, &mut t, usable);
        assert_ne!(t, before, "the intake has the setup now");
        assert_eq!(t.mount, before.mount);
    }
}
