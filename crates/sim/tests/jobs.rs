//! Every way the app suggests for a job, played: on the game's own field, with the robot's own
//! buttons, for every game that comes with the app.
use library::Library;
use model::math::*;
use model::*;
use rayon::prelude::*;
use sim::game::{Doing, GamePack};
use sim::suggest::{self, Answer, Need, Season, Way};
use sim::world::{Scene, Spawn, World};

fn season(id: &str, lib: &Library) -> Season { Season::new(&GamePack::builtin(id).unwrap(), lib) }

struct Play { p: Project, w: World }

impl Play {
    /// The robot at `at` (x, y, yaw), with these pieces and none of the field's own.
    fn new(s: &Season, lib: &Library, r: &Robot, at: V3, pieces: Vec<Spawn>, feeders: bool) -> Self {
        let mut p = Project::new("job");
        p.game = s.pack.id.clone();
        p.robot = r.clone();
        let mut g = s.pack.clone();
        g.pieces.clear();
        let mut scene = Scene::field(&g);
        scene.start = at;
        scene.pieces = pieces;
        scene.game_pieces = feeders;
        let w = World::new(&p, lib, scene).unwrap();
        Play { p, w }
    }
    fn run(&mut self, seconds: f64) { let end = self.w.time + seconds; while self.w.time < end { self.w.step(); } }
    fn button(&self, wants: &dyn Fn(&Action) -> bool) -> Button { self.p.robot.controls.bindings.iter().find(|b| wants(&b.action)).map(|b| b.button).expect("a button for it") }
    fn go_to(&mut self, position: Option<Id>, seconds: f64) {
        let Some(id) = position else { return };
        let b = self.button(&|a| matches!(a, Action::Preset { preset } if *preset == id));
        self.w.button(b, true);
        self.w.button(b, false);
        self.run(seconds);
    }
    /// the button that runs a mechanism's rollers in, or its flywheel, or its feed
    fn roll(&mut self, mech: Id, forward: bool) {
        let m = self.p.robot.mechanism(mech).unwrap();
        let shafts: Vec<Id> = self.p.robot.shafts.iter().filter(|x| m.links.contains(&x.link)).map(|x| x.id).collect();
        let drives: Vec<Id> = self.p.robot.drives.iter().filter(|d| matches!(d.target, DriveTarget::Shaft { shaft } if shafts.contains(&shaft))).map(|d| d.id).collect();
        let b = self.button(&|a| matches!(a, Action::Run { drive, value, .. } if drives.contains(drive) && (*value > 0.0) == forward));
        self.w.button(b, true);
    }
    fn held(&self) -> usize { self.w.holders().iter().filter(|h| h.2).count() }
}

/// A piece lying still, crosswise to a robot facing `yaw`.
fn lying(lib: &Library, piece: &str, at: V3, yaw: f64) -> Spawn {
    let k = sim::piece::PieceKind::from_library(lib.piece(piece).unwrap());
    Spawn { piece: piece.into(), pos: at, quat: qmul(axis_angle([0.0, 0.0, 1.0], yaw), k.resting().1), lin: [0.0; 3], ang: [0.0; 3] }
}

/// Plays a job with a robot that's said to do it; what went wrong, if anything.
fn play(s: &Season, lib: &Library, r: &Robot, need: &Need, a: &Answer) -> Result<(), String> {
    let front = r.frame.length / 2.0 + r.frame.bumper_thickness;
    // an open bit of carpet to pick up on
    let open = [-5.6 * s.pack.own().eq("blue").then_some(1.0).unwrap_or(-1.0), -2.4, 0.0];
    match need {
        Need::Floor(piece) => {
            let d = suggest::size(lib.piece(piece).unwrap()).0;
            let mut p = Play::new(s, lib, r, open, vec![lying(lib, piece, [open[0] + front + 0.75, open[1], d / 2.0 + 0.002], 0.0)], false);
            p.go_to(a.position, 1.5);
            p.roll(a.by.unwrap(), true);
            p.run(0.8);
            p.w.cmd.drive = [0.8, 0.0, 0.0];
            for _ in 0..40 { p.run(0.05); if p.held() > 0 { return Ok(()); } }
            Err(format!("didn't pick it up: it's at {:.2?}, the robot at {:.2?}, zones {:.2?}", p.w.piece_positions(), p.w.chassis_pose().pos, p.w.pickup_zones().iter().map(|z| (z.1.pos, z.2)).collect::<Vec<_>>()))
        }
        Need::Feeder(piece) | Need::Carry(piece) => {
            let f = s.pack.feeders.iter().find(|f| f.piece == *piece && f.alliance == s.pack.own()).ok_or("no feeder")?;
            let out = f.dir[1].atan2(f.dir[0]);
            // bumpers up against the station; or, for something held out in front, back far enough
            // that what's dropped falls into it
            let m = r.mechanism(a.by.unwrap()).unwrap();
            let mut back = front + 0.12;
            if !matches!(m.kind, MechKind::Intake | MechKind::Hopper) {
                let z = m.pickup.as_ref().unwrap();
                let mut v = r.start_values();
                if let Some(p) = a.position.and_then(|at| r.controls.presets.iter().find(|p| p.id == at)) { v.extend(r.position_targets(p)); }
                let zone = r.poses_at(&v)[&z.link].apply(z.center);
                let (vz, vx) = (f.speed * norm(f.dir)[2], f.speed * norm(f.dir)[0].hypot(norm(f.dir)[1]));
                let fall = (vz + (vz * vz + 2.0 * 9.81 * (f.pos[2] - zone[2]).max(0.0)).sqrt()) / 9.81;
                back = (zone[0] + vx * fall).max(back);
            }
            let at = [f.pos[0] + out.cos() * back, f.pos[1] + out.sin() * back, out + std::f64::consts::PI];
            let mut p = Play::new(s, lib, r, at, vec![], true);
            p.go_to(a.position, 0.0);
            p.roll(a.by.unwrap(), true);
            // an intake waits for what drops, then drives over it
            let want = if matches!(need, Need::Carry(_)) { 8.min(f.stock as usize) } else { 1 };
            let intake = a.says.contains("once they've dropped");
            for i in 0..240 {
                p.run(0.05);
                if intake { let t = i as f64 * 0.05; let v = if t % 4.0 < 2.0 { -0.7 } else { 0.7 }; p.w.cmd.drive = [v, 0.0, 0.0]; }
                if p.held() >= want { return Ok(()); }
            }
            Err(format!("holds {} after 12 s; pieces at {:.2?}, zones {:.2?}", p.held(), p.w.piece_positions().iter().filter(|x| !x.1 && x.0[0].abs() < 20.0).take(4).collect::<Vec<_>>(), p.w.pickup_zones().iter().map(|z| (z.1.pos, z.2)).collect::<Vec<_>>()))
        }
        Need::Goal(i) => {
            let goal = &s.goals[*i];
            let by = a.by.unwrap();
            let d = suggest::size(lib.piece(&goal.piece).unwrap()).0;
            // something to score: dropped where a mechanism that leads there picks up
            let feeds = |id: Id| { let mut at = Some(id); for _ in 0..9 { if at == Some(by) { return true; } at = at.and_then(|x| r.mechanism(x)?.pass.as_ref()?.to); } false };
            let (zone, size) = r.mechanisms.iter().filter(|m| feeds(m.id) && m.pickup.is_some()).find(|m| m.id == by || matches!(m.kind, MechKind::Intake | MechKind::Hopper)).map(|m| { let p = m.pickup.as_ref().unwrap(); (Pose::new(p.center, p.quat), p.size) }).ok_or("nothing picks up")?;
            let _ = size;
            let link = r.mechanisms.iter().find_map(|m| m.pickup.as_ref().filter(|p| p.center == zone.pos).map(|p| (p.link, m.id))).unwrap();
            let there = r.poses_at(&r.start_values())[&link.0].mul(&zone);
            let start = if let Some(away) = a.away {
                let mid = s.pack.zones[goal.zone].center;
                let from = r.mechanism(by).unwrap().holders[0].pose.pos[0];
                [mid[0] - goal.heading.cos() * (away + from), mid[1] - goal.heading.sin() * (away + from), goal.heading]
            } else {
                [goal.at[0] - goal.heading.cos() * 1.6, goal.at[1] - goal.heading.sin() * 1.6, goal.heading]
            };
            let world = Pose::new([start[0], start[1], 0.0], axis_angle([0.0, 0.0, 1.0], start[2]));
            let mut piece = lying(lib, &goal.piece, world.apply(there.pos), start[2]);
            piece.pos[2] = piece.pos[2].max(d / 2.0 + 0.002);
            let mut p = Play::new(s, lib, r, start, vec![piece], false);
            p.roll(link.1, true);
            for _ in 0..40 { p.run(0.05); if p.held() > 0 { break; } }
            if p.held() == 0 { return Err("couldn't load it".into()); }
            if a.away.is_some() {
                p.roll(by, true);
                p.run(4.0);
            } else {
                p.go_to(a.position, 3.0);
                // drive in until the piece is where it should be let go
                let holder = |p: &Play| p.w.holders().iter().find(|h| h.0 == by).unwrap().1;
                for _ in 0..200 {
                    let left = dot(sub([goal.at[0], goal.at[1], 0.0], [holder(&p)[0], holder(&p)[1], 0.0]), [goal.heading.cos(), goal.heading.sin(), 0.0]);
                    if left < 0.01 { break; }
                    p.w.cmd.drive = [(2.0 * left).clamp(0.05, 0.8), 0.0, 0.0];
                    p.run(0.02);
                }
                p.w.cmd.drive = [0.0; 3];
                p.run(0.3);
                p.roll(by, false);
                p.run(2.5);
            }
            if p.w.matched.score > 0.0 && p.w.matched.log.iter().any(|e| e.what.contains(&goal.kind)) { return Ok(()); }
            let at = goal.at;
            Err(format!("no score: let go at {:.2?} for {at:.2?}, robot {:.2?}, piece {:.2?}, log {:?}", p.w.holders().iter().find(|h| h.0 == by).map(|h| h.1), p.w.chassis_pose().pos, p.w.piece_positions(), p.w.matched.log.iter().map(|e| &e.what).collect::<Vec<_>>()))
        }
        Need::Task(i) => {
            let t = &s.pack.tasks[*i];
            let Doing::Climb { at, .. } = &t.does else { return Ok(()) };
            let m = r.mechanism(a.by.unwrap()).unwrap();
            let tip = templates::tip(r, m);
            // facing across the field, with the hook at the bar
            let yaw = if at[0][0].abs() > 5.0 { std::f64::consts::PI } else { 0.0 };
            let side = if yaw == 0.0 { 1.0 } else { -1.0 };
            // under a CAGE, or with the bumpers just short of the TOWER's uprights
            let place = if side < 0.0 { [at[0][0] + 0.06 + front, at[0][1], yaw] } else { [at[0][0] - tip[0], at[0][1], yaw] };
            let mut p = Play::new(s, lib, r, place, vec![], false);
            p.w.start_match();
            p.w.matched.time = s.pack.timing.ends() - 8.0;
            let preset = |p: &Play, n: &str| p.p.robot.controls.presets.iter().find(|x| x.name.starts_with(n)).map(|x| x.id);
            let up = preset(&p, "Hook up");
            p.go_to(up, 2.0);
            let down = preset(&p, "Climb");
            p.go_to(down, 12.0);
            let done = p.w.matched.tasks.iter().any(|x| x.0 == t.name);
            if done { Ok(()) } else { Err(format!("tasks {:?}, robot at {:.2?}", p.w.matched.tasks, p.w.chassis_pose().pos)) }
        }
    }
}

/// Each way does the job it's for, on the field. Nothing's suggested that doesn't work.
#[test]
fn every_way_does_its_job() {
    let lib = library_with_the_blank_game();
    let seasons = all_seasons(&lib);
    let empty = Project::new("t").robot;
    let mut plays: Vec<(&Season, String, Need, Way)> = vec![];
    for s in &seasons {
        for j in &s.jobs {
            if s.does(&empty, &lib, &j.need).done { continue; }
            for w in s.ways(&empty, &lib, &j.need) {
                if !w.open { plays.push((s, format!("{}: {} with {}", s.pack.id, j.title, w.name), j.need.clone(), w)); }
            }
        }
    }
    assert!(plays.len() > 25, "{} ways", plays.len());
    let bad: Vec<String> = plays.par_iter().filter_map(|(s, name, need, w)| {
        let a = s.does(&w.robot, &lib, need);
        play(s, &lib, &w.robot, need, &a).err().map(|e| format!("{name}: {e}"))
    }).collect();
    assert!(bad.is_empty(), "{} of {} don't:\n{}", bad.len(), plays.len(), bad.join("\n"));
}

/// The library with the blank game's own piece in it, as the app loads one.
fn library_with_the_blank_game() -> Library {
    let mut lib = Library::builtin();
    lib.load_overlay(std::path::Path::new("../../assets/games/template")).unwrap();
    lib
}

fn all_seasons(lib: &Library) -> Vec<Season> {
    let mut out: Vec<Season> = GamePack::ids().iter().map(|id| season(id, lib)).collect();
    out.push(Season::new(&GamePack::load(std::path::Path::new("../../assets/games/template")).unwrap(), lib));
    out
}

/// Whatever the game asks, there's a way to do it, or a reason there isn't.
#[test]
fn every_job_has_a_way() {
    let lib = library_with_the_blank_game();
    let r = Project::new("t").robot;
    for s in all_seasons(&lib) {
        assert!(s.jobs.len() >= 5, "{}: {:?}", s.pack.id, s.jobs.iter().map(|j| &j.title).collect::<Vec<_>>());
        for j in &s.jobs {
            let done = s.does(&r, &lib, &j.need).done;
            let ways = s.ways(&r, &lib, &j.need);
            let driving = matches!(&j.need, Need::Task(i) if !matches!(s.pack.tasks[*i].does, Doing::Climb { .. }));
            assert_eq!(done, driving, "{}: {}", s.pack.id, j.title);
            // two RUNGS up takes letting go of one, which the app doesn't play
            let known = matches!(j.title.as_str(), "TOWER LEVEL 2" | "TOWER LEVEL 3");
            assert_eq!(ways.is_empty(), done || known, "{}: {}", s.pack.id, j.title);
            for w in &ways { assert!(!w.why.is_empty() && !w.parts.is_empty(), "{}: {}", j.title, w.name); }
        }
    }
}

/// Adding the first way for one job after another ends with one robot that does them all, or that
/// was told what it gave up.
#[test]
fn jobs_add_up_to_one_robot() {
    let lib = library_with_the_blank_game();
    let mut bad = vec![];
    for s in all_seasons(&lib) {
        let one_piece = |j: &suggest::Job, piece: &str| match &j.need { Need::Floor(p) | Need::Feeder(p) | Need::Carry(p) => p == piece, Need::Goal(i) => s.goals[*i].piece == piece, Need::Task(_) => true };
        let mut pieces: Vec<Option<&str>> = vec![None];
        for g in &s.goals { if !pieces.contains(&Some(&g.piece)) { pieces.push(Some(&g.piece)); } }
        for piece in pieces {
            for backwards in [false, true] {
                let case = format!("{}, {}{}", s.pack.id, piece.unwrap_or("everything"), if backwards { ", last job first" } else { "" });
                let mut r = Project::new("t").robot;
                let mut order: Vec<&suggest::Job> = s.jobs.iter().filter(|j| piece.is_none_or(|p| one_piece(j, p))).collect();
                if backwards { order.reverse(); }
                let mut gave_up: Vec<String> = vec![];
                let mut heavy = false;
                for j in &order {
                    if s.does(&r, &lib, &j.need).done { continue; }
                    let before: Vec<&suggest::Job> = s.jobs.iter().filter(|j| s.does(&r, &lib, &j.need).done).collect();
                    match s.ways(&r, &lib, &j.need).into_iter().find(|w| !w.open) {
                        Some(w) => {
                            let lost: Vec<String> = before.iter().filter(|b| !s.does(&w.robot, &lib, &b.need).done).map(|b| b.title.clone()).collect();
                            if lost != w.gives_up { bad.push(format!("{case}: {} by \"{}\" loses {lost:?} and says {:?}", j.title, w.name, w.gives_up)); }
                            gave_up.extend(lost);
                            heavy |= w.why.iter().any(|x| x.starts_with("Heavy"));
                            r = w.robot;
                        }
                        None if j.title.starts_with("TOWER LEVEL") => {}
                        None => bad.push(format!("{case}: no way for {} on {:?}: {}", j.title, r.mechanisms.iter().map(|m| &m.name).collect::<Vec<_>>(), s.does(&r, &lib, &j.need).says)),
                    }
                }
                if !gave_up.is_empty() { bad.push(format!("{case}: gave up {gave_up:?}")); }
                // what an intake picks up goes to something that scores it
                for m in r.mechanisms.iter().filter(|m| m.kind == model::MechKind::Intake && m.pass.as_ref().is_none_or(|p| p.to.is_none())) { bad.push(format!("{case}: the {} keeps what it picks up", m.name)); }
                let missing: Vec<&str> = order.iter().filter(|j| !s.does(&r, &lib, &j.need).done && !j.title.starts_with("TOWER LEVEL")).map(|j| j.title.as_str()).collect();
                if missing.iter().any(|m| !gave_up.iter().any(|g| g == m)) { bad.push(format!("{case}: ends without {missing:?}")); }
                println!("{case}: {:.0} lb, {:?}, {:?}", r.inspection_mass() / library::LB, r.mechanisms.iter().map(|m| &m.name).collect::<Vec<_>>(), r.controls.presets.iter().map(|p| &p.name).collect::<Vec<_>>());
                if let Some(most) = s.pack.robot_size.as_ref().and_then(|x| x.weight) && r.inspection_mass() > most && !heavy { bad.push(format!("{case}: weighs {:.0} lb", r.inspection_mass() / library::LB)); }
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// The intakes and claws it sizes take their pieces in full physics too, not only in Concept.
#[test]
fn what_it_sizes_grips_in_full_physics() {
    let lib = library_with_the_blank_game();
    let r = Project::new("t").robot;
    let mut bad = vec![];
    for s in all_seasons(&lib) {
        let mut pieces: Vec<&str> = s.jobs.iter().filter_map(|j| match &j.need { Need::Floor(p) => Some(p.as_str()), _ => None }).collect();
        pieces.dedup();
        for piece in pieces {
            let p = lib.piece(piece).unwrap();
            let (small, _) = suggest::size(p);
            // off the carpet, for what an intake takes
            if small < 0.25 {
                let fit = suggest::fit(&templates::Template::folding_intake(), piece, &r, Some(&s.pack), &lib).unwrap();
                let b = suggest::on_the_bench(&fit.template, piece).unwrap();
                let took = (1..=6).into_par_iter().filter(|k| { let t = sim::bench::trial(&b, &lib, None, *k).unwrap(); t.acquired && t.peak_current > 1.0 }).count();
                if took < 6 { bad.push(format!("{}: the {} intake took {took} of 6", s.pack.id, p.name)); }
            }
            // into a claw, held out level
            let fit = suggest::fit(&templates::Template::claw_default(), piece, &r, Some(&s.pack), &lib).unwrap();
            let mut b = Project::new("claw");
            b.robot.drivetrain = None;
            let mut t = fit.template;
            t.mount.offset = [0.45, 0.0, 0.8];
            let id = templates::add(&mut b.robot, t).unwrap();
            for m in &mut b.robot.mechanisms { m.fidelity = Fidelity::Full; }
            let m = b.robot.mechanism(id).unwrap();
            let mouth = b.robot.rollers[0].center[0] + 0.0254 + small / 2.0;
            let drive = m.pickup.as_ref().unwrap().drive.unwrap();
            b.robot.controls.roller_hold_amps.insert(drive, 10.0);
            let mut scene = Scene::bench();
            let mut sp = lying(&lib, piece, [mouth, 0.0, 0.8], 0.0);
            sp.lin = [-1.0, 0.0, 0.3];
            scene.pieces.push(sp);
            let mut w = World::new(&b, &lib, scene).unwrap();
            w.cmd.run.insert(drive, 10.0);
            while w.time < 0.6 { w.step(); }
            w.cmd.run.clear();
            while w.time < 1.6 { w.step(); }
            let at = w.piece_positions()[0].0;
            if (at[2] - 0.8).abs() > 0.05 || at[0] > mouth - 0.01 { bad.push(format!("{}: the {} claw let it go: it's at {at:.2?}, from {mouth:.2}", s.pack.id, p.name)); }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// The Bench search ends with setups that take the piece, and never ranks one that missed first.
#[test]
fn the_bench_search_finds_a_setup_that_works() {
    let lib = Library::builtin();
    let r = Project::new("t").robot;
    for (game, piece) in [("reefscape-2025", "coral-2025"), ("rebuilt-2026", "fuel-2026")] {
        let s = season(game, &lib);
        let fit = suggest::fit(&templates::Template::folding_intake(), piece, &r, Some(&s.pack), &lib).unwrap();
        let t0 = std::time::Instant::now();
        let tried = suggest::best(&fit.template, piece, &lib);
        println!("{piece}: {} setups in {:.1?}", tried.len(), t0.elapsed());
        for x in &tried { println!("  {:24} {:.2} in  {}/{}  {:.2}  {:.2} s  {:.0} A", x.wheel, x.squeeze / library::IN, x.took, x.of, x.forgives, x.seconds, x.amps); }
        assert!(tried.len() >= 8, "{piece}: {} setups", tried.len());
        assert_eq!(tried[0].took, tried[0].of, "{piece}: {:?}", tried[0]);
        assert!(tried.windows(2).all(|w| w[0].took >= w[1].took));
        // really Full: rollers that touch a piece draw current, and setups differ
        assert!(tried[0].amps > 1.0 && tried.iter().any(|x| (x.amps - tried[0].amps).abs() > 1.0), "{piece} ran in Concept");
    }
}

/// Everything in the catalogue arrives legal: inside the starting limits of either game, on a robot
/// with nothing else on it.
#[test]
fn everything_in_the_catalogue_starts_legal() {
    use sim::size::{Limits, Measurements};
    let lib = Library::builtin();
    let mut bad = vec![];
    for (game, piece) in [("reefscape-2025", "coral-2025"), ("reefscape-2025", "algae-2025"), ("rebuilt-2026", "fuel-2026")] {
        let s = season(game, &lib);
        let size = s.pack.robot_size.clone().unwrap();
        for k in model::MechKind::ALL {
            let mut r = Project::new("t").robot;
            let Some(f) = s.start(k, None, piece, &r, &lib) else { assert_eq!(k, model::MechKind::Custom); continue };
            templates::add(&mut r, f.template).unwrap();
            let m = Measurements::measure(&r, &lib, &r.poses_at(&r.start_values()));
            if !Limits::for_pose(&size, true).fits(&m) && !f.why.iter().any(|w| w.contains("too big")) { bad.push(format!("{game} {piece} {}: {:.2} m tall, out {:.2?}: {:?}", k.label(), m.height(), m.sides.map(|x| x.metres), f.why)); }
            if f.why.iter().any(|w| w.contains("too big")) { println!("{game} {piece} {}: {:?}", k.label(), f.why); }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
