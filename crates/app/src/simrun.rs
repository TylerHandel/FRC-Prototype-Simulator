//! The simulation on its own thread (PLAN.md D15). The interface sends it messages (load this
//! project, play, drive, press a button); it steps in real time (or slower or faster) and leaves
//! the latest snapshot and a recording where the interface can read them.
use bevy::prelude::*;
use library::Library;
use model::{Button, Id, Project};
use sim::world::{Scene, TubeOrientation, World};
use sim::Snapshot;
use std::collections::VecDeque;
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SceneKind { Carpet, Field, Bench, TestDrive }

pub enum SceneSetup {
    Carpet,
    Field(Option<Box<sim::game::Found>>),
    Bench,
    TestDrive { pieces: Vec<library::Piece>, selected: String, tube: TubeOrientation, field: Option<Box<sim::game::GamePack>> },
}

impl SceneSetup {
    fn kind(&self) -> SceneKind {
        match self {
            Self::Carpet => SceneKind::Carpet, Self::Field(_) => SceneKind::Field,
            Self::Bench => SceneKind::Bench, Self::TestDrive { .. } => SceneKind::TestDrive,
        }
    }
}

pub enum Msg {
    /// Build the world for this project; keep the state across if the scene is the same (an edit)
    Load { project: Box<Project>, scene: SceneSetup, keep: bool },
    /// The archetype drawing is kinematic. Release the previous simulation until Drive is opened.
    Unload,
    Play(bool),
    Speed(f64),
    StepOnce,
    Reset,
    PlacePracticePiece { id: String, tube: TubeOrientation, claw: Option<Id> },
    ReefAlign { right: bool, down: bool },
    Drive { v: [f64; 3], field_relative: bool },
    Button(Button, bool),
    Run(Id, Option<f64>),
    Target(Id, f64),
    StartMatch,
    /// back to practice, from where the robot is
    EndMatch,
    /// jumps the match's clock (screenshots)
    MatchTime(f64),
    Release(Id),
}

pub struct Shared {
    pub snap: Option<Snapshot>,
    /// a recording of the run, a sample every 10 ms of sim time (D16)
    pub history: VecDeque<Snapshot>,
    pub error: Option<String>,
    pub warnings: Vec<String>,
    pub playing: bool,
    pub speed: f64,
    /// sim seconds per wall second, over the last half second
    pub realtime: f64,
    pub kind: SceneKind,
    pub field: Option<String>,
    /// bumped each time a world is built
    pub generation: u64,
    pub bench_throws: u32,
    pub log: Vec<sim::game::Event>,
    /// the last match, summed up at the buzzer
    pub card: Option<sim::game::Card>,
    pub drive_names: Vec<(Id, String)>,
    pub dt: f64,
}

impl Shared {
    fn new() -> Self {
        Shared {
            snap: None, history: VecDeque::new(), error: None, warnings: vec![], playing: true, speed: 1.0, realtime: 1.0,
            kind: SceneKind::Carpet, field: None, generation: 0, bench_throws: 0, log: vec![], card: None, drive_names: vec![], dt: 0.002,
        }
    }
    pub fn test_drive_ready(&self) -> bool {
        self.kind == SceneKind::TestDrive && self.snap.is_some() && self.error.is_none()
    }
}

#[derive(Resource, Clone)]
pub struct Sim { pub tx: Sender<Msg>, pub shared: Arc<Mutex<Shared>> }

impl Sim {
    /// One with no simulation behind it, to draw panels with.
    #[cfg(test)]
    pub fn for_tests() -> Self { Sim { tx: std::sync::mpsc::channel().0, shared: Arc::new(Mutex::new(Shared::new())) } }
    pub fn send(&self, m: Msg) { let _ = self.tx.send(m); }
    pub fn snap(&self) -> Option<Snapshot> { self.shared.lock().ok().and_then(|s| s.snap.clone()) }
    pub fn playing(&self) -> bool { self.shared.lock().is_ok_and(|s| s.playing) }
}

pub struct SimPlugin;

impl Plugin for SimPlugin {
    fn build(&self, app: &mut App) {
        let (tx, rx) = channel();
        let shared = Arc::new(Mutex::new(Shared::new()));
        let s2 = shared.clone();
        std::thread::Builder::new().name("simulation".into()).spawn(move || run(rx, s2)).expect("simulation thread");
        app.insert_resource(Sim { tx, shared });
    }
}

const HISTORY_EVERY: f64 = 0.01;
const HISTORY_MAX: usize = 30_000;

fn build(project: &Project, lib: &Library, setup: &SceneSetup, throw: u32) -> anyhow::Result<World> {
    match setup {
        SceneSetup::Carpet => World::new(project, lib, Scene::carpet()),
        SceneSetup::TestDrive { pieces, selected, tube, field } => {
            let mut lib = lib.clone();
            lib.pieces.clone_from(pieces);
            let mut w = World::practice(project, &lib, selected, field.as_deref())?;
            if *tube != TubeOrientation::Crosswise { w.place_piece(selected, *tube, None); }
            Ok(w)
        }
        SceneSetup::Field(game) => {
            let found = game.as_ref().ok_or_else(|| anyhow::anyhow!("no game pack '{}'", project.game))?;
            // the pack's own pieces join the library
            let mut lib = lib.clone();
            if let Some(d) = &found.dir { lib.load_overlay(d).map_err(|e| anyhow::anyhow!("the game pack's pieces.json: {e}"))?; }
            World::new(project, &lib, Scene::field(&found.pack))
        }
        SceneSetup::Bench => {
            let mut scene = Scene::bench();
            scene.carpet_speed = project.bench.speed;
            let project = &sim::bench::ready(project);
            let probe = World::new(project, lib, scene.clone())?;
            let bumper = project.robot.frame.length / 2.0 + project.robot.frame.bumper_thickness;
            let front = probe.roller_x_range().map_or(bumper, |r| r.1).max(bumper);
            drop(probe);
            let mut rng = sim::bench::Rng::new(project.bench.seed + throw as u64);
            scene.pieces.push(sim::bench::spawn(project, lib, front, &mut rng)?);
            let mut w = World::new(project, lib, scene)?;
            for t in sim::bench::default_run(project) {
                match project.robot.drive(t.drive).map(|d| &d.target) {
                    Some(model::DriveTarget::Shaft { .. }) => { w.cmd.run.insert(t.drive, t.value); }
                    Some(model::DriveTarget::Joint { .. }) => { w.cmd.targets.insert(t.drive, t.value); }
                    None => {}
                }
            }
            Ok(w)
        }
    }
}

/// A drag in the inspector sends a Load every frame. Only the last of the loads waiting matters, so
/// build that one, not each in turn; it keeps the old world's state only if every load it stands
/// for would have (a change of scene among them starts afresh).
fn coalesce_loads(pending: &mut Vec<Msg>) {
    let loads = pending.iter().filter(|m| matches!(m, Msg::Load { .. })).count();
    if loads < 2 { return; }
    let mut keep_all = true;
    let mut seen = 0;
    pending.retain(|m| {
        let Msg::Load { keep, .. } = m else { return true };
        seen += 1;
        keep_all &= *keep;
        seen == loads
    });
    if let Some(Msg::Load { keep, .. }) = pending.iter_mut().rev().find(|m| matches!(m, Msg::Load { .. })) { *keep = keep_all; }
}

fn run(rx: Receiver<Msg>, shared: Arc<Mutex<Shared>>) {
    let lib = {
        let mut l = Library::builtin();
        let _ = l.load_overlay(&crate::settings::app_dir().join("library"));
        l
    };
    let mut world: Option<World> = None;
    let mut project: Option<Project> = None;
    let mut setup = SceneSetup::Carpet;
    let mut kind = SceneKind::Carpet;
    let mut playing = true;
    let mut speed = 1.0;
    let mut last_hist = -1.0;
    let mut wall = Instant::now();
    let mut sim_debt = 0.0f64;
    let mut rt_wall = Instant::now();
    let mut rt_sim = 0.0;
    let mut throw = 0u32;
    let mut step_once = false;
    let mut pending: Vec<Msg> = vec![];
    loop {
        // take every message waiting (or wait a little when there's nothing to run)
        let timeout = if world.is_some() && playing { std::time::Duration::from_millis(0) } else { std::time::Duration::from_millis(20) };
        match rx.recv_timeout(timeout) {
            Ok(m) => { pending.push(m); while let Ok(m) = rx.try_recv() { pending.push(m); } }
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
            Err(_) => return,
        }
        coalesce_loads(&mut pending);
        for m in pending.drain(..) {
            match m {
                Msg::Unload => {
                    world = None;
                    project = None;
                    step_once = false;
                    let mut s = shared.lock().unwrap();
                    s.snap = None;
                    s.field = None;
                    s.error = None;
                    s.warnings.clear();
                }
                Msg::Load { project: p, scene, keep } => {
                    let k = scene.kind();
                    let same = keep && k == kind && world.is_some();
                    if k != kind { throw = 0; }
                    match build(&p, &lib, &scene, throw) {
                        Ok(mut w) => {
                            if same { if let Some(old) = &world { w.carry_from(old); } }
                            let mut s = shared.lock().unwrap();
                            s.error = None;
                            s.warnings = w.warnings.clone();
                            s.kind = k;
                            s.field = w.scene.game.as_ref().map(|g| g.id.clone());
                            s.generation += 1;
                            s.drive_names = p.robot.drives.iter().map(|d| (d.id, d.name.clone())).collect();
                            s.dt = w.dt;
                            if !same { s.history.clear(); s.log.clear(); last_hist = -1.0; }
                            s.snap = Some(w.snapshot());
                            world = Some(w);
                            project = Some(*p);
                            kind = k;
                            setup = scene;
                        }
                        Err(e) => { shared.lock().unwrap().error = Some(format!("{e}")); }
                    }
                    wall = Instant::now(); sim_debt = 0.0;
                }
                Msg::Play(b) => { playing = b; wall = Instant::now(); sim_debt = 0.0; }
                Msg::Speed(x) => { speed = x; }
                Msg::StepOnce => { step_once = true; }
                Msg::Reset => {
                    if let Some(p) = &project {
                        throw += 1;
                        if let Ok(w) = build(p, &lib, &setup, throw) {
                            let mut s = shared.lock().unwrap();
                            s.history.clear(); s.log.clear(); s.generation += 1; s.snap = Some(w.snapshot());
                            world = Some(w); last_hist = -1.0;
                        }
                    }
                }
                Msg::ReefAlign { right, down } => if let Some(w) = &mut world { w.reef_align(right, down); },
                Msg::PlacePracticePiece { id, tube: orientation, claw } => {
                    if let (Some(w), SceneSetup::TestDrive { selected, tube, .. }) = (&mut world, &mut setup)
                        && w.place_piece(&id, orientation, claw)
                    {
                        let mut s = shared.lock().unwrap();
                        if *selected != id { s.generation += 1; }
                        *selected = id;
                        *tube = orientation;
                        s.snap = Some(w.snapshot());
                    }
                }
                Msg::Drive { v, field_relative } => if let Some(w) = &mut world { w.cmd.drive = v; w.cmd.field_relative = field_relative; },
                Msg::Button(b, down) => if let Some(w) = &mut world { w.button(b, down); },
                Msg::Run(d, v) => if let Some(w) = &mut world { match v { Some(v) => { w.cmd.run.insert(d, v); } None => { w.cmd.run.remove(&d); } } },
                Msg::Target(d, v) => if let Some(w) = &mut world { w.cmd.targets.insert(d, v); },
                Msg::StartMatch => if let Some(w) = &mut world { w.start_match(); let mut s = shared.lock().unwrap(); s.log.clear(); s.card = None; },
                Msg::MatchTime(t) => if let Some(w) = &mut world { w.matched.time = t; },
                Msg::EndMatch => if let Some(w) = &mut world { w.end_match(); shared.lock().unwrap().card = None; },
                Msg::Release(m) => if let Some(w) = &mut world { w.cmd.release.push(m); },
            }
        }
        let Some(w) = &mut world else { continue };
        // how much sim time is owed: wall time times speed, at most a tenth of a second at once
        let now = Instant::now();
        let dtw = now.duration_since(wall).as_secs_f64();
        wall = now;
        if playing { sim_debt = (sim_debt + dtw * speed).min(0.1); } else { sim_debt = 0.0; }
        let mut n = 0;
        let budget = Instant::now();
        while (sim_debt >= w.dt || step_once) && budget.elapsed().as_secs_f64() < 0.03 {
            w.step();
            sim_debt -= w.dt;
            step_once = false;
            n += 1;
            if w.time - last_hist >= HISTORY_EVERY {
                last_hist = w.time;
                let snap = w.snapshot();
                let mut s = shared.lock().unwrap();
                s.history.push_back(snap);
                if s.history.len() > HISTORY_MAX { s.history.pop_front(); }
            }
            if !w.engine.finite() { playing = false; shared.lock().unwrap().error = Some("The simulation blew up. Reset it (R), and look for a joint without limits or a very stiff wheel.".into()); break; }
        }
        // the Bench throws again when a throw is done
        if kind == SceneKind::Bench && w.time > project.as_ref().map_or(1.5, |p| p.bench.duration) + 0.4 {
            throw += 1;
            if let Some(p) = &project { if let Ok(nw) = build(p, &lib, &setup, throw) { *w = nw; let mut s = shared.lock().unwrap(); s.bench_throws = throw; s.generation += 1; s.history.clear(); last_hist = -1.0; } }
        }
        if n > 0 {
            rt_sim += n as f64 * w.dt;
            let snap = w.snapshot();
            let mut s = shared.lock().unwrap();
            s.snap = Some(snap);
            s.playing = playing;
            s.speed = speed;
            s.log = w.matched.log.clone();
            if s.card.is_some() != w.card.is_some() { s.card = w.card.clone(); }
            let el = rt_wall.elapsed().as_secs_f64();
            if el > 0.5 { s.realtime = rt_sim / el; rt_wall = Instant::now(); rt_sim = 0.0; }
        } else {
            let mut s = shared.lock().unwrap();
            s.playing = playing;
            s.speed = speed;
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }
}

#[cfg(test)]
mod coalesce_tests {
    use super::*;

    fn load(keep: bool) -> Msg { Msg::Load { project: Box::new(model::Project::new("t")), scene: SceneSetup::Carpet, keep } }

    /// A burst of loads (a drag) builds one world, after the messages that came before it and
    /// before the ones that came after; one fresh start among them makes the one load fresh.
    #[test]
    fn only_the_last_queued_load_is_built() {
        let mut q = vec![load(true), Msg::Play(true), load(false), Msg::StepOnce, load(true), Msg::StartMatch];
        coalesce_loads(&mut q);
        assert_eq!(q.len(), 4);
        assert!(matches!(q[0], Msg::Play(true)) && matches!(q[1], Msg::StepOnce));
        assert!(matches!(q[2], Msg::Load { keep: false, .. }));
        assert!(matches!(q[3], Msg::StartMatch));
        let mut q = vec![load(true), load(true)];
        coalesce_loads(&mut q);
        assert!(matches!(q.as_slice(), [Msg::Load { keep: true, .. }]));
        let mut q = vec![Msg::Reset, load(true)];
        coalesce_loads(&mut q);
        assert_eq!(q.len(), 2, "a single load is left alone");
    }
}
