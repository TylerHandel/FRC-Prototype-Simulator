//! For checking a build without a person at it: with FPS_SHOT=<file.png> the app opens a starting
//! project (FPS_SHOT_STARTER=<n>, the examples in order; past the last, a blank robot) in a temporary folder, goes to a
//! workspace (FPS_SHOT_WS=build|rig|bench|field|analyze|home), waits FPS_SHOT_WAIT frames (240),
//! saves a screenshot and exits. FPS_SHOT_BENCH=1 runs the Bench's wheel comparison first;
//! FPS_SHOT_MATCH=<s> plays a match from that second;
//! FPS_SHOT_KEYS=KeyW,KeyF holds those keys down the whole time.
use bevy::prelude::*;
use bevy::render::view::screenshot::{save_to_disk, Screenshot};

use crate::state::{AppState, Workspace};

pub struct ShotPlugin;

impl Plugin for ShotPlugin {
    fn build(&self, app: &mut App) {
        if let Ok(path) = std::env::var("FPS_SHOT") {
            app.insert_resource(Shot { path, frames: 0, taken: false })
                .add_systems(Startup, open)
                .add_systems(PreUpdate, hold_keys.after(bevy::input::InputSystems))
                .add_systems(Update, (shoot, keep_at, play_match));
        }
    }
}

#[derive(Resource)]
struct Shot { path: String, frames: u32, taken: bool }

fn open(mut st: ResMut<AppState>) {
    if let Ok(dir) = std::env::var("FPS_SHOT_PROJECT") {
        st.open(dir.into());
        st.ws = std::env::var("FPS_SHOT_WS").map(|w| Workspace::from_key(&w)).unwrap_or(Workspace::Build);
        if st.ws == Workspace::Rig { st.import.stage = crate::ui::rig::Stage::Done; }
        return;
    }
    let n: usize = std::env::var("FPS_SHOT_STARTER").ok().and_then(|s| s.parse().ok()).unwrap_or(0);
    let mut p = crate::projects::starters().into_iter().nth(n).map_or_else(|| model::Project::new("My robot"), |s| (s.make)());
    let ws = std::env::var("FPS_SHOT_WS").map(|w| Workspace::from_key(&w)).unwrap_or(Workspace::Build);
    // FPS_SHOT_GAME=<id>: the project plays that game
    if let Ok(id) = std::env::var("FPS_SHOT_GAME") { p.game = id; }
    st.settings.projects_dir = std::env::temp_dir().join("fps-shot");
    st.start_new(p);
    st.ws = ws;
    if std::env::var_os("FPS_SHOT_CONTROLS").is_some() { st.assembly.open_controls(); }
    if std::env::var_os("FPS_SHOT_TEST_DRIVE").is_some() { st.assembly.open_drive(); }
    if std::env::var_os("FPS_SHOT_FIELD_OVERVIEW").is_some() { st.assembly.show_field_overview(); }
    if std::env::var_os("FPS_SHOT_SIZE_CHECKS").is_some() { st.assembly.show_size_checks(); }
    // FPS_SHOT_SHOW=<view>,<layer>: side, top or 3d; jobs, mechanisms or parts. FPS_SHOT_JOB=<n>: that job is open
    for x in std::env::var("FPS_SHOT_SHOW").unwrap_or_default().split(',') { st.assembly.show(x.trim()); }
    if let Some(i) = std::env::var("FPS_SHOT_JOB").ok().and_then(|x| x.parse().ok()) { crate::ui::build::Jobs::show(&mut st, i); }
    if let Some(i) = std::env::var("FPS_SHOT_SELECT").ok().and_then(|x| x.parse::<usize>().ok()) { st.sel = st.project().robot.mechanisms.get(i).map_or(crate::state::Selection::Robot, |m| crate::state::Selection::Mechanism(m.id)); }
    // FPS_SHOT_DRAW=1: the draw-panels tool is in hand
    if std::env::var_os("FPS_SHOT_DRAW").is_some() { st.assembly.show("draw"); }
    if std::env::var("FPS_SHOT_BENCH").is_ok() {
        let mut p = st.project().clone();
        p.bench.compare = vec!["am-compliant-4in-35a".into(), "am-compliant-4in-60a".into(), "wcp-flex-4in-45a".into()];
        let lib = st.lib.clone();
        st.doc.edit("Compare", |x| x.bench.compare = p.bench.compare.clone());
        let out = sim::bench::compare(&p, &lib, &p.bench.compare).into_iter().zip(p.bench.compare.iter()).map(|(r, w)| (lib.wheel(w).map_or(w.clone(), |x| x.name.clone()), r.map_err(|e| e.to_string()))).collect();
        st.bench.results = out;
    }
    // FPS_SHOT_SWEEP=1: a two-way sweep (speed by roller height), shown as a heat map
    if std::env::var("FPS_SHOT_SWEEP").is_ok() {
        let p = st.project().clone();
        let lib = st.lib.clone();
        let intake = p.robot.mechanisms.iter().find(|m| matches!(m.template.as_ref().map(|t| &t.params), Some(model::templates::Params::Intake { .. }))).map_or(0, |m| m.id);
        let axes = vec![sim::bench::Axis::Speed(vec![0.5, 1.0, 1.5, 2.0]), sim::bench::Axis::Template { mechanism: intake, field: "height".into(), values: vec![5.8 * library::IN, 6.0 * library::IN, 6.2 * library::IN, 6.4 * library::IN] }];
        st.bench.rows = vec![(0, "0.5, 1, 1.5, 2".into()), (4, "5.8, 6.0, 6.2, 6.4".into())];
        st.bench.sweep = sim::bench::sweep(&p, &lib, &axes, 4);
        st.bench.sweep_axes = axes;
        st.bench.show_sweep = true;
        st.bench.outcome = 3;
    }
}

fn hold_keys(mut keys: ResMut<ButtonInput<KeyCode>>) {
    let Ok(list) = std::env::var("FPS_SHOT_KEYS") else { return };
    for k in list.split(',') {
        let code = match k.trim() { "KeyW" => KeyCode::KeyW, "KeyA" => KeyCode::KeyA, "KeyD" => KeyCode::KeyD, "KeyS" => KeyCode::KeyS, "KeyF" => KeyCode::KeyF, "KeyJ" => KeyCode::KeyJ, "KeyK" => KeyCode::KeyK, "ArrowLeft" => KeyCode::ArrowLeft, _ => continue };
        keys.press(code);
    }
}

fn shoot(mut commands: Commands, mut shot: ResMut<Shot>, mut exit: MessageWriter<AppExit>) {
    shot.frames += 1;
    let wait: u32 = std::env::var("FPS_SHOT_WAIT").ok().and_then(|s| s.parse().ok()).unwrap_or(240);
    if !shot.taken && shot.frames >= wait {
        commands.spawn(Screenshot::primary_window()).observe(save_to_disk(shot.path.clone()));
        shot.taken = true;
    }
    if shot.taken && shot.frames >= wait + 30 { exit.write(AppExit::Success); }
}

/// FPS_SHOT_MATCH=<s>: a match is running, that far in.
fn play_match(shot: Res<Shot>, mut st: ResMut<AppState>, sim: Res<crate::simrun::Sim>) {
    let Some(at) = std::env::var("FPS_SHOT_MATCH").ok().and_then(|x| x.parse::<f64>().ok()) else { return };
    if shot.frames == 5 { st.match_pending = true; }
    if shot.frames == 30 { sim.send(crate::simrun::Msg::MatchTime(at)); }
}

/// FPS_SHOT_KEEP_AT=<frame>: keep the run (Analyze's "Keep this run") at that frame.
fn keep_at(shot: Res<Shot>, mut st: ResMut<crate::state::AppState>, sim: Res<crate::simrun::Sim>) {
    let Some(at) = std::env::var("FPS_SHOT_KEEP_AT").ok().and_then(|x| x.parse::<u32>().ok()) else { return };
    if shot.frames == at { crate::ui::analyze::keep(&mut st, &sim); }
}
