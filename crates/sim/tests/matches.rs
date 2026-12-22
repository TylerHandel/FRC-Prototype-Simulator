//! A match's parts: phases, goals that only count some of the time, what the robot itself does for
//! points, and the card at the buzzer.
use library::Library;
use model::templates::{self, Params, Template};
use model::*;
use sim::game::{Card, GamePack};
use sim::world::{Scene, World};

fn robot(game: &str, with: Vec<Template>) -> Project {
    let mut p = Project::new("match");
    p.game = game.into();
    for t in with { templates::add(&mut p.robot, t).unwrap(); }
    p
}

fn world(p: &Project, at: [f64; 3]) -> World {
    let g = GamePack::builtin(&p.game).unwrap();
    let mut s = Scene::field(&g);
    s.start = at;
    World::new(p, &Library::builtin(), s).unwrap()
}

fn run(w: &mut World, seconds: f64) { let end = w.time + seconds; while w.time < end { w.step(); } }

#[test]
fn rebuilt_runs_through_its_phases_and_the_hubs_take_turns() {
    let g = GamePack::builtin("rebuilt-2026").unwrap();
    let t = &g.timing;
    for (at, phase, left) in [(0.0, "AUTO", 20.0), (21.0, "Pause", 2.0), (23.0, "TRANSITION SHIFT", 10.0), (33.0, "SHIFT 1", 25.0), (60.0, "SHIFT 2", 23.0), (133.0, "END GAME", 30.0), (163.0, "Over", 0.0)] {
        assert_eq!(t.at(at), (phase, left), "{at} s");
    }
    let hub = |name: &str| g.zones.iter().find(|z| z.name == name).unwrap();
    // blue scored more in AUTO: its HUB sits SHIFT 1 out, then they alternate (Table 6-3)
    let (blue, red) = (hub("Blue HUB"), hub("Red HUB"));
    for (at, b, r) in [(10.0, true, true), (25.0, true, true), (45.0, false, true), (70.0, true, false), (95.0, false, true), (120.0, true, false), (140.0, true, true), (167.0, false, false)] {
        assert_eq!((blue.counts(t, at, true), red.counts(t, at, false)), (b, r), "{at} s");
    }
    // FUEL still counts for 3 s after a HUB goes inactive, and after TELEOP
    assert!(blue.counts(t, 35.0, true) && !blue.counts(t, 36.5, true) && blue.counts(t, 165.5, true));
}

#[test]
fn a_piece_in_an_inactive_hub_scores_nothing() {
    let p = robot("rebuilt-2026", vec![]);
    let lib = Library::builtin();
    let mut g = GamePack::builtin("rebuilt-2026").unwrap();
    g.pieces.clear();
    let drop_at = |t: f64, auto_points: f64| {
        let mut s = Scene::field(&g);
        let z = &g.zones[0];
        s.pieces.push(sim::world::Spawn { piece: "fuel-2026".into(), pos: [z.center[0], z.center[1], z.center[2] + 0.3], quat: math::QI, lin: [0.0; 3], ang: [0.0; 3] });
        let mut w = World::new(&p, &lib, s).unwrap();
        w.start_match();
        w.matched.time = t;
        w.matched.auto_piece_points = auto_points;
        run(&mut w, 0.8);
        (w.matched.score, w.matched.record.wasted, w.matched.log.clone())
    };
    assert_eq!(drop_at(45.0, 5.0).0, 0.0, "blue won AUTO, so SHIFT 1 is red's");
    assert_eq!(drop_at(45.0, 5.0).1, 1);
    assert_eq!(drop_at(45.0, 0.0).0, 1.0, "blue didn't, so it's blue's");
    assert_eq!(drop_at(70.0, 5.0).0, 1.0, "and SHIFT 2 is the other way round");
}

#[test]
fn leaving_and_parking_count_when_the_manual_says() {
    let mut p = robot("reefscape-2025", vec![]);
    p.robot.controls.bindings.clear();
    // on the starting line: AUTO ends with no LEAVE
    let mut w = world(&p, [-1.3, -1.5, 0.0]);
    w.start_match();
    w.matched.time = 14.9;
    run(&mut w, 0.3);
    assert_eq!(w.matched.score, 0.0);
    // off it: 3 points, once, at the end of AUTO and not before
    let mut w = world(&p, [-3.0, -3.0, 0.0]);
    w.start_match();
    run(&mut w, 0.2);
    assert_eq!(w.matched.score, 0.0);
    w.matched.time = 14.9;
    run(&mut w, 0.3);
    assert_eq!((w.matched.score, w.matched.log.last().unwrap().what.as_str()), (3.0, "LEAVE"));
    // robots are off between AUTO and TELEOP, then on again
    w.cmd.drive = [2.0, 0.0, 0.0];
    let x = w.chassis_pose().pos[0];
    run(&mut w, 1.0);
    assert!((w.chassis_pose().pos[0] - x).abs() < 0.02, "off in the pause");
    w.matched.time = 18.1;
    run(&mut w, 1.0);
    assert!(w.chassis_pose().pos[0] - x > 0.8, "on in TELEOP");
    // parked at the end: 2 points, 3 s after the buzzer
    let mut w = world(&p, [0.0, 2.0, 0.0]);
    w.start_match();
    w.matched.time = 152.9;
    run(&mut w, 2.0);
    assert_eq!(w.matched.score, 0.0);
    assert!(w.card.is_none());
    run(&mut w, 1.5);
    assert_eq!(w.matched.score, 2.0);
    assert_eq!(w.card.as_ref().unwrap().sources, vec![("PARK".to_string(), 1, 2.0)]);
}

/// A hook that comes down onto a CAGE holds it, and its own motor lifts the robot; one that isn't
/// strong enough stalls with the wheels on the carpet, and the robot only parks.
#[test]
fn a_strong_enough_climber_lifts_the_robot() {
    let hook = |ratio: f64| {
        let mut t = Template::hook_default();
        t.mount.offset = [0.3, 0.0, 0.1];
        if let Params::Hook { ratio: r, .. } = &mut t.params { *r = ratio; }
        t
    };
    let climb = |ratio: f64| {
        let p = robot("reefscape-2025", vec![hook(ratio)]);
        let c = &p.robot.controls;
        let preset = |n: &str| c.presets.iter().find(|x| x.name.ends_with(n)).unwrap().targets[0].clone();
        let (up, down) = (preset("up"), preset("down"));
        // facing the field's middle under a CAGE, its tip beside it
        let mut w = world(&p, [-0.3, 1.0541, 0.0]);
        w.start_match();
        w.matched.time = 140.0;
        w.cmd.targets.insert(up.drive, up.value);
        run(&mut w, 1.5);
        assert!(w.chassis_pose().pos[2].abs() < 0.01, "going up doesn't take hold: {:?}", w.chassis_pose().pos);
        w.cmd.targets.insert(down.drive, down.value);
        let mut peak = 0.0f64;
        for _ in 0..2500 { w.step(); peak = peak.max(w.snapshot().drives[0].current); }
        let lifted = w.chassis_pose();
        w.matched.time = 152.5;
        run(&mut w, 4.0);
        println!("{ratio}:1 lifted {:.3} m, held {:.3} m, {peak:.0} A, tasks {:?}", lifted.pos[2], w.chassis_pose().pos[2], w.matched.tasks);
        (lifted, w)
    };
    let (up, w) = climb(25.0);
    assert!(up.pos[2] > 0.3, "lifted {:.3} m", up.pos[2]);
    let e = up.euler_deg();
    assert!(e[0].abs() < 5.0 && e[1].abs() < 5.0, "hangs level: {e:?}");
    assert_eq!(w.matched.tasks, vec![("Shallow CAGE".to_string(), 6.0)], "a CAGE or PARK, not both");
    let (weak, w) = climb(2.0);
    assert!(weak.pos[2] < 0.02, "too weak to lift it: {:.3} m", weak.pos[2]);
    assert_eq!(w.matched.tasks, vec![("PARK".to_string(), 2.0)]);
}

#[test]
fn the_card_adds_up_the_match() {
    let g = GamePack::builtin("reefscape-2025").unwrap();
    let mut m = sim::game::Match { running: true, filled: vec![0; g.zones.len()], ..Default::default() };
    let ev = |time: f64, source: &str, points: f64| sim::game::Event { time, what: format!("scored Blue {source}"), points, source: source.into() };
    m.log = vec![ev(5.0, "L4 1l", 7.0), ev(20.0, "L4 1r", 5.0), ev(28.0, "L4 2l", 5.0), ev(40.0, "L4 2r", 5.0), ev(50.0, "PROCESSOR", 6.0)];
    m.tasks = vec![("Deep CAGE".into(), 12.0), ("LEAVE".into(), 3.0)];
    m.log.push(ev(156.0, "Deep CAGE", 12.0));
    m.score = m.log.iter().map(|e| e.points).sum();
    m.record.broken = vec![("over the extension limit".into(), 3.2, 41.0)];
    let c = Card::of(&m, &g);
    assert_eq!(c.score, 40.0);
    assert_eq!(c.sources, vec![("L4".into(), 4, 22.0), ("Deep CAGE".into(), 1, 12.0), ("PROCESSOR".into(), 1, 6.0)]);
    let l4 = c.cycles.iter().find(|x| x.0 == "L4").unwrap();
    assert_eq!((l4.1, l4.2), (4, 10.0), "5, 15, 8 and 12 s: the middle is 10");
    let coral = &c.ranking[0];
    assert!(!coral.earned && coral.got.contains("L4 4 of 7") && coral.got.contains("L1 0 of 7"), "{}", coral.got);
    assert_eq!((c.ranking[1].earned, c.ranking[1].got.as_str()), (false, "BARGE points 12 of 16"));
    assert_eq!(c.record.broken[0].1, 3.2);
}

/// Reaching out past the limit during a match is noted, with how long it lasted.
#[test]
fn a_match_notes_rules_broken_while_moving() {
    let mut t = Template::arm_default();
    t.mount.offset = [0.3, 0.0, 0.3];
    if let Params::Arm { length, start_deg, .. } = &mut t.params { *length = 0.9; *start_deg = 90.0; }
    let p = robot("reefscape-2025", vec![t]);
    let mut w = world(&p, [-3.0, -3.0, 0.0]);
    w.start_match();
    run(&mut w, 0.5);
    assert!(w.matched.record.broken.is_empty(), "upright, it's inside: {:?}", w.matched.record.broken);
    let d = p.robot.drives[0].id;
    w.cmd.targets.insert(d, 0.0);
    run(&mut w, 3.0);
    let b = &w.matched.record.broken;
    assert!(b.iter().any(|b| b.0 == "over the extension limit" && b.1 > 1.0), "{b:?}");
    assert!(w.matched.record.energy > 0.0 && w.matched.record.lowest_voltage > 6.0 && w.matched.record.empty > 3.0);
}
