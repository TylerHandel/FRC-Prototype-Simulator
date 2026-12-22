//! How fast it runs. In a test binary of its own, with one test, so nothing else is running while
//! the clock is: `cargo test` runs one binary at a time, but a binary's tests all at once.
use library::Library;
use model::Project;
use sim::world::{Scene, World};

/// M6 gate: the REBUILT field, with its 456 loose FUEL, runs faster than real time.
#[test]
fn the_rebuilt_field_runs_faster_than_real_time() {
    let lib = Library::builtin();
    let g = sim::game::GamePack::builtin("rebuilt-2026").expect("the pack reads");
    let mut p = Project::new("rebuilt");
    p.game = "rebuilt-2026".into();
    let mut w = World::new(&p, &lib, Scene::field(&g)).unwrap();
    let t = std::time::Instant::now();
    while w.time < 3.0 { w.step(); }
    let secs = t.elapsed().as_secs_f64();
    println!("3 s of field in {secs:.2} s ({:.1}x real time, {} pieces)", 3.0 / secs, w.piece_positions().len());
    assert!(secs < 3.0, "{secs:.2} s for 3 s of field");
}
