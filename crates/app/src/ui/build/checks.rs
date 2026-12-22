//! The strip above the drawing: whether it's legal, what it weighs and what's missing. Click one
//! for the details.
use std::collections::HashMap;

use bevy_egui::egui::{self, Color32, RichText, Ui};
use library::units::{Kind, format};
use model::validate::{self, Severity, Target};
use model::{Id, Pose};
use sim::size::{EPS, FACES, Limits, Measurements};

use super::{AppState, Selection};
use crate::ui::widgets::*;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Check { Size, Weight, Missing }

pub(super) struct Guides {
    pub limits: Limits,
    pub floor: f64,
}

/// `poses`: the robot as it's shown; `start`: that's how it starts a match. Some: draw the limits.
pub(super) fn strip(ui: &mut Ui, st: &mut AppState, poses: &HashMap<Id, Pose>, start: bool) -> Option<Guides> {
    let over = breaks(ui, st);
    let has_limits = st.game(false).is_ok_and(|g| g.pack.robot_size.is_some());
    let most = st.game(false).ok().and_then(|g| g.pack.robot_size.as_ref()?.weight);
    let mass = st.unit(Kind::Mass);
    let r = &st.project().robot;
    let weight = r.inspection_mass();
    let heavy = most.is_some_and(|m| weight > m + 1e-6);
    let issues: Vec<validate::Issue> = validate::issues(r, &st.lib).into_iter().filter(|i| i.severity != Severity::Info).collect();
    let bad = issues.iter().any(|i| i.severity == Severity::Error);
    let size = if !has_limits { ("Size: no limits for this game".into(), MUTED) } else if over.is_empty() { ("Size: legal".to_string(), GOOD) } else { ("Size: over the limit".into(), WARN) };
    let weigh = (match most { Some(m) if r.drivetrain.is_some() => format!("Weight: {} of {}", format(weight, mass), format(m, mass)), _ => format!("Weight: {}", format(weight, mass)) }, if heavy { WARN } else { GOOD });
    let missing = match issues.len() { 0 => ("Nothing missing".to_string(), GOOD), 1 => ("1 thing to fix".into(), if bad { BAD } else { WARN }), n => (format!("{n} things to fix"), if bad { BAD } else { WARN }) };
    ui.horizontal_wrapped(|ui| for (check, (text, color)) in [(Check::Size, size), (Check::Weight, weigh), (Check::Missing, missing)] {
        let on = st.assembly.check == Some(check);
        if ui.selectable_label(on, RichText::new(text).color(if on { Color32::WHITE } else { color })).on_hover_text("Click for the details").clicked() { st.assembly.check = if on { None } else { Some(check) }; }
    });
    match st.assembly.check? {
        Check::Size => ui.group(|ui| sizes(ui, st, poses, start, &over)).inner,
        Check::Weight => { ui.group(|ui| crate::ui::weight::show(ui, st, false)); None }
        Check::Missing => { ui.group(|ui| missing_list(ui, st, &issues)); None }
    }
}

/// Where the robot breaks the game's size rules: starting, and at each saved position. Kept until
/// the robot changes, and not worked out while something is dragged.
fn breaks(ui: &Ui, st: &mut AppState) -> std::sync::Arc<Vec<(String, Option<Id>)>> {
    type Kept = ((u64, u64), std::sync::Arc<Vec<(String, Option<Id>)>>);
    let key = egui::Id::new("size_breaks");
    let size = st.game(false).ok().and_then(|g| g.pack.robot_size.clone());
    let now = (st.doc.revision, st.game_revision);
    if let Some(k) = ui.data(|d| d.get_temp::<Kept>(key)) && (k.0 == now || ui.input(|i| i.pointer.primary_down())) { return k.1; }
    let r = &st.project().robot;
    let mut out = vec![];
    if let (Some(size), true) = (&size, r.drivetrain.is_some()) {
        let mut look = |values, start, what: String, at: Option<Id>| {
            let m = Measurements::measure(r, &st.lib, &r.poses_at(&values));
            if !Limits::for_pose(size, start).fits(&m) { out.push((what, at)); }
        };
        look(r.start_values(), true, "How it starts".into(), None);
        for p in &r.controls.presets {
            let mut v = r.start_values();
            v.extend(r.position_targets(p));
            look(v, false, p.name.clone(), Some(p.id));
        }
    }
    let out = std::sync::Arc::new(out);
    ui.data_mut(|d| d.insert_temp(key, (now, out.clone())));
    out
}

fn sizes(ui: &mut Ui, st: &mut AppState, poses: &HashMap<Id, Pose>, start: bool, over: &[(String, Option<Id>)]) -> Option<Guides> {
    let profile = match st.game(false) {
        Ok(game) => game.pack.robot_size.clone().ok_or_else(|| "This game pack has no robot size limits.".to_owned()),
        Err(e) => Err(e.clone()),
    };
    if !over.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(WARN, "Over the limit:");
            for (name, position) in over {
                if ui.link(name).on_hover_text("Show it").clicked() { st.assembly.preview = position.map_or(super::Preview::Start, super::Preview::Position); }
            }
        });
    }
    let m = Measurements::measure(&st.project().robot, &st.lib, poses);
    let limits = profile.as_ref().ok().map(|p| Limits::for_pose(p, start));
    ui.label(RichText::new(if start { "As drawn, held to the starting limits:" } else { "As drawn, held to the limits during a match:" }).color(MUTED).size(12.0));
    let unit = st.unit(Kind::Length);
    let format = |v| format(v, unit);
    let mut select = None;
    let part = |owner: Option<Id>| owner.and_then(|id| st.project().robot.mechanism(id)).map_or("Frame", |m| &m.name);
    let mut row = |ui: &mut Ui, name: &str, measured: f64, max: Option<f64>, owner: Option<Id>| {
        let mut text = format!("{name}   {}", format(measured));
        if let Some(max) = max {
            text.push_str(&format!(" of {}", format(max)));
            if measured > max + EPS {
                ui.horizontal_wrapped(|ui| {
                    ui.colored_label(WARN, format!("{text}   ({} over)", format(measured - max)));
                    if ui.link(part(owner)).on_hover_text("Select it").clicked() { select = Some(owner.map_or(Selection::Robot, Selection::Mechanism)); }
                });
                return;
            }
        }
        ui.label(text);
    };
    row(ui, "Around the frame", m.perimeter, limits.map(|l| l.perimeter), None);
    row(ui, "Height", m.height(), limits.and_then(|l| l.height), m.top.owner.or(m.below_floor.owner));
    if m.extended() == 0 {
        row(ui, "Past the frame", 0.0, limits.map(|l| l.extension), None);
    } else {
        for (face, p) in FACES.iter().zip(&m.sides).filter(|(_, p)| p.metres > EPS) {
            row(ui, &format!("Past the frame, {}", face.to_lowercase()), p.metres, limits.map(|l| l.extension), p.owner);
        }
        let longest_side = m.sides.iter().map(|s| s.metres).fold(0.0, f64::max);
        if m.reach.metres > longest_side + EPS { row(ui, "Past a corner", m.reach.metres, limits.map(|l| l.extension), m.reach.owner); }
    }
    if limits.is_some_and(|l| l.one_side) && m.extended() > 1 {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(WARN, format!("It reaches out of {} sides at once. This game allows one.", m.extended()));
            for (face, p) in FACES.iter().zip(&m.sides).filter(|(_, p)| p.metres > EPS) {
                if ui.link(format!("{face}: {}", part(p.owner))).clicked() { select = Some(p.owner.map_or(Selection::Robot, Selection::Mechanism)); }
            }
        });
    }
    ui.horizontal_wrapped(|ui| {
        ui.weak(if limits.is_some() { "Dashed lines show the limits. Bumpers don't count." } else { "Bumpers don't count." });
        match &profile {
            Ok(p) if !p.source.is_empty() => { ui.hyperlink_to("Season manual", &p.source); }
            Ok(_) => {}
            Err(e) => { ui.label(e); }
        }
    });
    if let Some(sel) = select { st.sel = sel; }
    limits.map(|limits| Guides { limits, floor: -m.below_floor.metres })
}

fn missing_list(ui: &mut Ui, st: &mut AppState, issues: &[validate::Issue]) {
    if issues.is_empty() { ui.label(RichText::new("Nothing stops this robot from running.").color(GOOD)); }
    for i in issues {
        let c = match i.severity { Severity::Error => BAD, Severity::Warning => WARN, Severity::Info => MUTED };
        if ui.add(egui::Label::new(RichText::new(&i.message).color(c)).sense(egui::Sense::click())).on_hover_text("Click to go to it").clicked() {
            st.sel = match i.target {
                Target::Link(l) => Selection::Link(l), Target::Joint(j) => Selection::Joint(j), Target::Drive(d) => Selection::Drive(d),
                Target::Roller(r) => Selection::Roller(r), Target::Mechanism(m) => Selection::Mechanism(m), Target::Electrical => Selection::Electrical,
                Target::Drivetrain => Selection::Drivetrain, Target::Robot => Selection::Robot,
            };
        }
    }
}

/// CAD's bottom panel: what's missing, and the battery.
pub fn bottom(ui: &mut Ui, st: &mut AppState, sim: &crate::simrun::Sim) {
    ui.columns(2, |cols| {
        let ui = &mut cols[0];
        heading(ui, "What's missing");
        let all = validate::issues(&st.project().robot, &st.lib);
        let (info, mut issues): (Vec<_>, Vec<_>) = all.into_iter().partition(|i| i.severity == Severity::Info);
        issues.extend(info.into_iter().take(6));
        egui::ScrollArea::vertical().id_salt("issues").max_height(140.0).show(ui, |ui| missing_list(ui, st, &issues));
        let ui = &mut cols[1];
        heading(ui, "Battery, last 10 s");
        crate::ui::analyze::mini_plot(ui, st, sim, 130.0);
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use library::Library;

    /// Every starter starts legal for its game (its starting limits, in its starting pose) or says it
    /// doesn't, keeps to the operating limits at each of its positions, and weighs in.
    #[test]
    fn starters_start_inside_their_games_limits() {
        let lib = Library::builtin();
        for starter in crate::projects::starters() {
            let (name, p) = (starter.title, (starter.make)());
            let r = &p.robot;
            if r.drivetrain.is_none() { continue; }
            assert_eq!(starter.game, Some(p.game.as_str()), "{name}");
            assert!(!r.mechanisms.is_empty() && r.controls.presets.len() > 1, "{name} has nothing on it");
            let size = sim::game::GamePack::builtin(&p.game).unwrap().robot_size.unwrap();
            assert!(r.inspection_mass() <= size.weight.unwrap(), "{name} is too heavy");
            let start = Measurements::measure(r, &lib, &r.poses_at(&r.start_values()));
            let legal = Limits::for_pose(&size, true).fits(&start);
            // one that can't start a match has to say so on its card
            assert_eq!(legal, !starter.about.contains("isn't legal"), "{name}: {:?}", start.sides.map(|s| s.metres));
            if !legal { continue; }
            for preset in &r.controls.presets {
                let mut v = r.start_values();
                v.extend(r.position_targets(preset));
                let m = Measurements::measure(r, &lib, &r.poses_at(&v));
                assert!(Limits::for_pose(&size, false).fits(&m), "{name}'s {} position is outside the operating limits", preset.name);
            }
        }
    }
}
