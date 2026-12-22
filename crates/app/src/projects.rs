//! Projects are folders (PLAN.md D10): robot.json, cad/ (the cadpack), runs/ (recordings).
//! Also the starting points offered on the Home screen.
use model::templates::{self, Template};
use model::{Fidelity, Project};
use sim::suggest::{Need, Season};
use std::path::{Path, PathBuf};

pub const FILE: &str = "robot.json";

pub fn load(dir: &Path) -> anyhow::Result<Project> {
    let s = std::fs::read_to_string(dir.join(FILE))?;
    Project::from_json(&s)
}

/// Saves by writing a new file and renaming it over the old, so a crash never leaves half a file.
pub fn save(dir: &Path, p: &Project) -> anyhow::Result<()> {
    std::fs::create_dir_all(dir)?;
    let tmp = dir.join("robot.json.tmp");
    std::fs::write(&tmp, p.to_json())?;
    std::fs::rename(&tmp, dir.join(FILE))?;
    Ok(())
}

/// A folder name that isn't taken yet, under `parent`.
pub fn fresh_dir(parent: &Path, name: &str) -> PathBuf {
    let clean: String = name.chars().map(|c| if c.is_alphanumeric() || c == ' ' || c == '-' || c == '_' { c } else { '_' }).collect();
    let mut d = parent.join(clean.trim());
    let mut i = 2;
    while d.exists() { d = parent.join(format!("{} {i}", clean.trim())); i += 1; }
    d
}

/// A starting point on the Home screen.
pub struct Starter {
    pub title: &'static str,
    pub about: &'static str,
    /// the game it's for; None: any
    pub game: Option<&'static str>,
    pub make: fn() -> Project,
}

/// A robot that does every job of a game that `want` picks, built the way the Jobs list builds one:
/// checked, legal, and with a button for each position.
fn by_jobs(name: &str, game: &str, want: fn(&Season, &Need) -> bool) -> Project {
    let lib = library::Library::builtin();
    let mut p = Project::new(name);
    p.game = game.into();
    if let Some(pack) = sim::game::GamePack::builtin(game) {
        let s = Season::new(&pack, &lib);
        let needs: Vec<Need> = s.jobs.iter().map(|j| j.need.clone()).filter(|n| want(&s, n)).collect();
        p.robot = s.make(name, &needs, &lib);
    }
    p
}

fn coral(s: &Season, n: &Need) -> bool {
    match n { Need::Floor(p) | Need::Feeder(p) | Need::Carry(p) => p == "coral-2025", Need::Goal(i) => s.goals[*i].piece == "coral-2025", Need::Task(_) => false }
}

fn arm_wrist_claw() -> Project {
    let mut p = Project::new("Arm, wrist and claw");
    // the pivot low and forward enough that the stowed claw starts inside the frame perimeter and
    // under REEFSCAPE's 42 in. starting height
    let mut arm = Template::arm_default();
    arm.mount.offset = [0.05, 0.0, 0.45];
    let a = templates::add(&mut p.robot, arm).unwrap();
    let mut w = Template::wrist_default();
    w.mount.on = Some(a);
    let wid = templates::add(&mut p.robot, w).unwrap();
    let mut c = Template::claw_default();
    c.mount.on = Some(wid);
    templates::add(&mut p.robot, c).unwrap();
    p
}

fn intake_on_the_bench() -> Project {
    let mut p = Project::new("Intake on the Bench");
    p.robot.drivetrain = None;
    // fixed, not folding: nothing but rollers to look at
    let i = templates::add(&mut p.robot, Template::intake_default()).unwrap();
    if let Some(m) = p.robot.mechanism_mut(i) { m.fidelity = Fidelity::Full; }
    p
}

/// The examples on the Home screen, each a robot to take apart.
pub fn starters() -> Vec<Starter> {
    vec![
        Starter { title: "CORAL scorer", about: "An elevator, a claw and a folding ground intake. Scores CORAL on every level.", game: Some("reefscape-2025"), make: || by_jobs("CORAL scorer", "reefscape-2025", coral) },
        Starter { title: "Upright CORAL scorer", about: "Takes a CORAL standing up, lifts it over an L4 branch and lowers it on. Shows the idea: its claw starts 12 in. outside the frame, so it isn't legal as it is.", game: Some("reefscape-2025"), make: model::templates::upright_reef_example },
        Starter { title: "Arm, wrist and claw", about: "A long arm with a wrist and a roller claw.", game: Some("reefscape-2025"), make: arm_wrist_claw },
        Starter { title: "FUEL shooter", about: "A folding intake, a hopper and a shooter, and a hook for the first RUNG.", game: Some("rebuilt-2026"), make: || by_jobs("FUEL shooter", "rebuilt-2026", |_, _| true) },
        Starter { title: "Intake on the Bench", about: "One roller intake on a stand, to try wheels and squeeze on a CORAL.", game: None, make: intake_on_the_bench },
    ]
}
