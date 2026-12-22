//! The Field (M4): drive on REEFSCAPE, timed cycles and matches, with a log of what scored when.
use bevy_egui::egui::{self, RichText, Ui};

use super::widgets::*;
use crate::simrun::{Msg, Sim};
use crate::state::AppState;

pub fn left(ui: &mut Ui, st: &mut AppState, sim: &Sim) {
    game_picker(ui, st);
    let g = st.game(false).ok().map(|f| f.pack.clone());
    let Some(g) = g else {
        if let Err(e) = st.game(false) { ui.colored_label(BAD, e.clone()); }
        return;
    };
    let g = Some(g);
    heading(ui, g.as_ref().map_or("Field", |g| g.name.as_str()));
    if let Some(g) = &g { hint(ui, &g.about); }
    let snap = sim.snap();
    if let Some(s) = &snap && s.phase == "Practice" {
        ui.label(RichText::new(format!("Practice  {:.0} points", s.score)).size(22.0).strong());
    }
    ui.horizontal(|ui| {
        let tip = g.as_ref().map_or(String::new(), |g| format!("{:.0} s of AUTO, then {:.0} s of TELEOP, scored as the game manual says", g.timing.auto, g.timing.teleop));
        if ui.button(RichText::new("Start a match").strong()).on_hover_text(tip).clicked() { st.match_pending = true; }
        if snap.as_ref().is_some_and(|s| s.phase != "Practice") && ui.button("Stop the match").on_hover_text("Back to practice, from where the robot is").clicked() { sim.send(Msg::EndMatch); }
        if ui.button("Back to the start").clicked() { sim.send(Msg::Reset); }
    });
    if let Some(g) = &g && !g.tasks.is_empty() {
        egui::CollapsingHeader::new("What scores").id_salt("what_scores").show(ui, |ui| for l in what_scores(g) { ui.label(l); });
    }
    ui.checkbox(&mut st.settings.field_relative, "Field-relative driving").on_hover_text("W drives away from the driver station, whichever way the robot faces");
    heading(ui, "How to play");
    hint(ui, "Drive with W A S D (or the left stick), turn with the arrow keys (or the right stick). Hold Shift to go slow.");
    hint(ui, "Drive up to a human player station: it hands you a piece. Run the intake over pieces on the carpet to pick them up.");
    hint(ui, "In Concept, let go of a piece close to where it scores and it's seated and counted (the scoring assist). In Full, it has to really land.");
    heading(ui, "Buttons");
    let r = st.project().robot.clone();
    for b in &r.controls.bindings {
        let what = match &b.action {
            model::Action::Preset { preset } => r.controls.presets.iter().find(|p| p.id == *preset).map_or("?".into(), |p| p.name.clone()),
            model::Action::Run { drive, value, .. } => format!("{} {}", if *value >= 0.0 { "run" } else { "reverse" }, r.drive(*drive).map_or("?".into(), |d| d.name.clone())),
            model::Action::Release { mechanism } => format!("let go ({})", r.mechanism(*mechanism).map_or("?".into(), |m| m.name.clone())),
        };
        ui.label(format!("{:?} / {}: {what}", b.button, r.controls.key(b.button)));
    }
}

/// Minutes and seconds, as the field's timer shows them.
fn clock(s: f64) -> String { let s = s.max(0.0).ceil() as u32; format!("{}:{:02}", s / 60, s % 60) }

/// Every way to score in this game, best first, in one line each.
fn what_scores(g: &sim::game::GamePack) -> Vec<String> {
    let pts = |auto: f64, teleop: f64| if auto == teleop || auto == 0.0 { format!("{teleop}") } else if teleop == 0.0 { format!("{auto} in AUTO") } else { format!("{teleop}, or {auto} in AUTO") };
    let mut out: Vec<(f64, String)> = vec![];
    for z in g.zones.iter().filter(|z| z.alliance == g.own()) {
        let l = format!("{}: {}", sim::game::goal_kind(&g.zones, &z.plain_name()), pts(z.auto_points, z.teleop_points));
        if !out.iter().any(|o| o.1 == l) { out.push((z.teleop_points, l)); }
    }
    for t in g.tasks.iter().filter(|t| t.alliance == g.own()) { out.push((t.points.max(t.auto_points), format!("{}: {}", sim::game::plain(&t.name), pts(t.auto_points, t.points)))); }
    out.sort_by(|a, b| b.0.total_cmp(&a.0));
    out.into_iter().map(|o| o.1).collect()
}

/// The match's clock, phase and score over the view, as on the field's screen.
pub fn hud(ctx: &egui::Context, st: &mut AppState, sim: &Sim, rect: egui::Rect) {
    let Some(s) = sim.snap().filter(|s| s.phase != "Practice" && !s.phase.is_empty()) else { return };
    let Some(t) = st.game(false).ok().map(|f| f.pack.timing.clone()) else { return };
    let m = sim::game::Match { running: true, time: s.match_time, ..Default::default() };
    egui::Area::new("match_hud".into()).fixed_pos(rect.center_top() + egui::vec2(0.0, 52.0)).pivot(egui::Align2::CENTER_TOP).show(ctx, |ui| {
        egui::Frame::popup(ui.style()).show(ui, |ui| ui.vertical_centered(|ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new(clock(m.remaining(&t))).size(28.0).strong());
                ui.separator();
                ui.vertical(|ui| {
                    let phase = match s.phase.as_str() { sim::game::PAUSE => "Robots off", sim::game::OVER => "Match over", p => p };
                    ui.label(RichText::new(phase).strong());
                    if !t.phases.is_empty() && !matches!(s.phase.as_str(), sim::game::AUTO | sim::game::OVER) { hint(ui, &format!("{} left of it", clock(s.phase_left))); }
                });
                ui.separator();
                ui.label(RichText::new(format!("{:.0} points", s.score)).size(20.0).strong());
            });
            for (goal, on) in &s.goals {
                let (text, color) = if *on { (format!("Your {goal} counts now"), GOOD) } else { (format!("Your {goal} isn't counting now"), WARN) };
                ui.label(RichText::new(text).color(color).strong());
            }
            let tasks: Vec<&str> = s.tasks.iter().map(String::as_str).filter(|t| *t != "LEAVE" || s.phase == sim::game::AUTO).collect();
            if !tasks.is_empty() { ui.label(format!("Doing: {}", tasks.join(", "))); }
        }));
    });
}

/// What a match came to, in plain lines under headings (the card, and its copy as text).
pub fn card_lines(c: &sim::game::Card, t: &sim::game::Timing) -> Vec<(&'static str, Vec<String>)> {
    let r = &c.record;
    let times = |n: u32| if n == 1 { "once".to_string() } else { format!("{n} times") };
    let mut points: Vec<String> = c.sources.iter().map(|(name, n, p)| if c.cycles.iter().any(|x| x.0 == *name) { format!("{name}: {n} scored, {p:.0} points") } else { format!("{name}: {p:.0} points") }).collect();
    if points.is_empty() { points.push("Nothing scored.".into()); }
    if r.wasted > 0 { points.push(format!("Reached a goal {} while it wasn't counting: no points.", times(r.wasted))); }
    let cycles = c.cycles.iter().filter(|x| x.1 >= 2).map(|(name, _, mid, [lo, hi])| if hi - lo < 0.5 { format!("{name}: {mid:.1} s a cycle") } else { format!("{name}: {mid:.1} s for a typical cycle, half of them between {lo:.1} and {hi:.1} s") }).collect();
    let ranking = c.ranking.iter().map(|x| format!("{}: {} ({}). {}", x.name, if x.earned { "earned" } else { "not yet" }, x.got, x.note).trim_end().to_string()).collect();
    let mut robot = vec![format!("{:.0} s with nothing held.", r.empty)];
    if r.waiting >= 0.5 { robot.push(format!("{:.0} s waiting at a human player.", r.waiting)); }
    robot.push(format!("Battery: {:.0} kJ used, {:.1} V at its lowest{}.", r.energy / 1000.0, r.lowest_voltage, if r.brownout > 0.0 { format!(", browned out for {:.1} s", r.brownout) } else { String::new() }));
    let rules = if r.broken.is_empty() { vec!["No size or possession limits broken.".into()] } else {
        r.broken.iter().map(|(what, long, first)| {
            let m = sim::game::Match { time: *first, ..Default::default() };
            format!("{} for {long:.1} s, first with {} left{}.", { let mut w = what.clone(); if let Some(a) = w.get_mut(0..1) { a.make_ascii_uppercase(); } w }, clock(m.remaining(t)), if *first < t.auto { " in AUTO" } else { "" })
        }).collect()
    };
    [("Points", points), ("Cycles", cycles), ("Ranking points", ranking), ("Your robot", robot), ("Rules", rules)].into_iter().filter(|x| !x.1.is_empty()).collect()
}

/// The match card at the buzzer.
pub fn match_card(ctx: &egui::Context, st: &mut AppState, sim: &Sim) {
    let Some(c) = sim.shared.lock().ok().and_then(|s| s.card.clone()) else { return };
    let Some(t) = st.game(false).ok().map(|f| f.pack.timing.clone()) else { return };
    let mut open = true;
    egui::Window::new(RichText::new(format!("Match over: {:.0} points", c.score)).size(20.0)).id("match_card".into()).open(&mut open).collapsible(false).default_width(460.0).anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO).show(ctx, |ui| {
        let lines = card_lines(&c, &t);
        for (title, l) in &lines {
            heading(ui, title);
            for x in l {
                let bad = *title == "Rules" && !c.record.broken.is_empty() || x.contains("browned out") || x.contains("wasn't counting");
                ui.label(if bad { RichText::new(x).color(WARN) } else { RichText::new(x) });
            }
        }
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            if ui.button(RichText::new("Play again").strong()).clicked() { st.match_pending = true; }
            if ui.button("Keep driving").on_hover_text("Back to practice, from where the robot is").clicked() { sim.send(Msg::EndMatch); }
            if ui.button("Copy as text").clicked() {
                ctx.copy_text(std::iter::once(format!("Match over: {:.0} points", c.score)).chain(lines.iter().flat_map(|(h, l)| std::iter::once(format!("\n{h}")).chain(l.iter().cloned()))).collect::<Vec<_>>().join("\n"));
                st.toast("Copied the match card");
            }
        });
    });
    if !open { sim.send(Msg::EndMatch); }
}

pub fn bottom(ui: &mut Ui, st: &mut AppState, sim: &Sim) {
    ui.columns(2, |cols| {
        let ui = &mut cols[0];
        heading(ui, "Cycle log");
        let log = sim.shared.lock().map(|s| s.log.clone()).unwrap_or_default();
        if log.is_empty() { hint(ui, "Picks and scores show up here, with the time between scores."); }
        let mut last_score: Option<f64> = None;
        let scores: Vec<f64> = log.iter().filter(|e| e.points > 0.0).map(|e| e.time).collect();
        egui::ScrollArea::vertical().id_salt("log").max_height(150.0).stick_to_bottom(true).show(ui, |ui| {
            for e in &log {
                let gap = if e.points > 0.0 { let g = last_score.map(|l| e.time - l); last_score = Some(e.time); g } else { None };
                let extra = gap.map_or(String::new(), |g| format!("  ({g:.1} s cycle)"));
                ui.label(format!("{:6.1} s  {}{}{}", e.time, e.what, if e.points > 0.0 { format!("  +{}", e.points) } else { String::new() }, extra));
            }
        });
        if scores.len() >= 2 {
            let mean = (scores[scores.len() - 1] - scores[0]) / (scores.len() - 1) as f64;
            ui.label(RichText::new(format!("{} scored, a cycle every {:.1} s on average", scores.len(), mean)).strong());
        }
        let ui = &mut cols[1];
        heading(ui, "Battery, last 10 s");
        super::analyze::mini_plot(ui, st, sim, 140.0);
    });
}

/// Which game: the packs that come with the app and any in the game packs folder, each with its
/// problems; the folder opens from here, and Reload picks up edits.
fn game_picker(ui: &mut Ui, st: &mut AppState) {
    if st.games.is_empty() { st.list_games(); }
    let current = st.project().game.clone();
    let shown = st.games.iter().find(|g| g.0 == current).map_or(current.clone(), |g| g.1.clone());
    let mut pick = None;
    ui.horizontal(|ui| {
        ui.label("Game");
        egui::ComboBox::from_id_salt("game").selected_text(shown).width(200.0).show_ui(ui, |ui| {
            for (id, name, problems) in &st.games {
                let label = if problems.is_empty() { name.clone() } else { format!("{name}  ({} to fix)", problems.len()) };
                if ui.selectable_label(*id == current, label).clicked() { pick = Some(id.clone()); }
            }
        });
    });
    ui.horizontal(|ui| {
        if ui.small_button("Open the game packs folder").on_hover_text("Put a game pack's folder here (see the kickoff guide)").clicked() {
            let d = st.games_dir();
            let _ = std::fs::create_dir_all(&d);
            open_folder(&d);
        }
        if ui.small_button("New game pack").on_hover_text("A small working example to start the new game from (the kickoff guide's step 1)").clicked() {
            let dir = (0..).map(|i| st.games_dir().join(if i == 0 { "new-game".to_string() } else { format!("new-game-{i}") })).find(|d| !d.exists()).unwrap();
            let id = dir.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
            let made = std::fs::create_dir_all(&dir)
                .and_then(|_| std::fs::write(dir.join("game.json"), TEMPLATE_GAME.replace("\"id\": \"new-game\"", &format!("\"id\": \"{id}\""))))
                .and_then(|_| std::fs::write(dir.join("pieces.json"), TEMPLATE_PIECES));
            match made {
                Ok(()) => {
                    st.list_games();
                    st.doc.edit("Game", |p| p.game = id.clone());
                    let _ = st.game(true);
                    open_folder(&dir);
                    st.toast(format!("Made {}: edit game.json, then Reload", dir.display()));
                }
                Err(e) => st.toast(format!("Could not make the pack: {e}")),
            }
        }
        if ui.small_button("Reload").on_hover_text("Read the packs again after editing one").clicked() {
            st.list_games();
            let _ = st.game(true);
            st.sim_rev = u64::MAX;
        }
    });
    if let Some(id) = pick {
        st.doc.edit("Game", |p| p.game = id);
        let _ = st.game(true);
    }
    if let Some((_, _, problems)) = st.games.iter().find(|g| g.0 == current) {
        if !problems.is_empty() {
            egui::CollapsingHeader::new(RichText::new(format!("{} things to fix in this game pack", problems.len())).color(WARN)).id_salt("game_problems").show(ui, |ui| {
                for p in problems { hint(ui, p); }
            });
        }
    }
}

fn open_folder(d: &std::path::Path) {
    let cmd = if cfg!(windows) { "explorer" } else if cfg!(target_os = "macos") { "open" } else { "xdg-open" };
    let _ = std::process::Command::new(cmd).arg(d).spawn();
}

/// The starting point for a new game pack (docs/KICKOFF.md step 1)
const TEMPLATE_GAME: &str = include_str!("../../../../assets/games/template/game.json");
const TEMPLATE_PIECES: &str = include_str!("../../../../assets/games/template/pieces.json");

#[cfg(test)]
mod tests {
    use super::*;
    use sim::game::{Card, GamePack, RankingResult, Record};

    #[test]
    fn the_card_reads_plainly() {
        let g = GamePack::builtin("reefscape-2025").unwrap();
        let c = Card {
            score: 40.0, sources: vec![("L4".into(), 4, 22.0), ("Deep CAGE".into(), 1, 12.0)], cycles: vec![("L4".into(), 4, 10.0, [7.25, 12.75])],
            ranking: vec![RankingResult { name: "CORAL RP".into(), got: "L4 4 of 7".into(), earned: false, note: String::new() }],
            record: Record { waiting: 12.0, empty: 40.0, energy: 61_000.0, lowest_voltage: 8.9, brownout: 0.0, wasted: 1, broken: vec![("over the extension limit".into(), 3.2, 108.0)] },
        };
        let all: Vec<String> = card_lines(&c, &g.timing).into_iter().flat_map(|x| x.1).collect();
        for want in ["L4: 4 scored, 22 points", "Deep CAGE: 12 points", "Reached a goal once while it wasn't counting: no points.", "L4: 10.0 s for a typical cycle, half of them between 7.2 and 12.8 s",
            "CORAL RP: not yet (L4 4 of 7).", "Battery: 61 kJ used, 8.9 V at its lowest.", "Over the extension limit for 3.2 s, first with 0:45 left."] {
            assert!(all.iter().any(|x| x == want), "{want:?} isn't in {all:#?}");
        }
        assert_eq!(what_scores(&g), ["Deep CAGE: 12", "PROCESSOR: 6", "Shallow CAGE: 6", "L4: 5, or 7 in AUTO", "L3: 4, or 6 in AUTO", "NET: 4", "L2: 3, or 4 in AUTO", "LEAVE: 3 in AUTO", "L1: 2, or 3 in AUTO", "PARK: 2"]);
    }
}
