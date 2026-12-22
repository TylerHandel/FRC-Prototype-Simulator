//! What the robot weighs, three ways: as inspection weighs it (no bumpers, no battery), with its
//! bumpers, and as it drives. The first two are held to the season's limits (R103 and R408 in 2025
//! and 2026), which the game pack gives.
use bevy_egui::egui::{RichText, Ui};
use library::units::{format, Kind};
use model::Robot;
use sim::game::RobotSize;

use super::widgets::*;
use crate::state::AppState;

/// One weight: its name, what it leaves out, kg, and the most the season allows.
struct Line { name: &'static str, about: &'static str, kg: f64, limit: Option<f64> }

impl Line { fn over(&self) -> bool { self.limit.is_some_and(|l| self.kg > l + 1e-6) } }

fn lines(r: &Robot, size: Option<&RobotSize>) -> [Line; 3] {
    [
        Line { name: "At inspection", about: "Without bumpers and battery, as the weight rule counts it", kg: r.inspection_mass(), limit: size.and_then(|s| s.weight) },
        Line { name: "With bumpers", about: "Without the battery", kg: r.bumpered_mass(), limit: size.and_then(|s| s.weight_with_bumpers) },
        Line { name: "As it drives", about: "Bumpers and battery on: what the physics uses", kg: r.driven_mass(), limit: None },
    ]
}

/// The three weights, one to a line. `brief` leaves out the middle one unless it's over.
pub fn show(ui: &mut Ui, st: &mut AppState, brief: bool) {
    let size = st.game(false).ok().and_then(|g| g.pack.robot_size.clone());
    let unit = st.unit(Kind::Mass);
    let r = &st.project().robot;
    let bench = r.drivetrain.is_none();
    for (i, l) in lines(r, size.as_ref()).iter().enumerate() {
        // a mechanism on the Bench's stand has nothing to weigh in
        if (bench && i < 2) || (brief && i == 1 && !l.over()) { continue; }
        let mut text = format!("{}: {}", l.name, format(l.kg, unit));
        if let Some(limit) = l.limit {
            text.push_str(&format!(" of {}", format(limit, unit)));
            if l.over() { text.push_str(&format!(" ({} over)", format(l.kg - limit, unit))); }
        }
        ui.label(RichText::new(text).color(if l.over() { WARN } else { MUTED }).size(12.0)).on_hover_text(l.about);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inspection_leaves_out_bumpers_and_battery_and_holds_the_seasons_limits() {
        let mut r = Robot::new("t");
        r.frame.chassis_mass = 60.0;
        r.link_mut(model::CHASSIS).unwrap().mass = Some(60.0);
        let out = r.frame.battery_mass + r.frame.bumper_mass;
        assert!((r.driven_mass() - 60.0).abs() < 1e-9 && (r.inspection_mass() - (60.0 - out)).abs() < 1e-9);
        for game in ["reefscape-2025", "rebuilt-2026"] {
            let size = sim::game::GamePack::builtin(game).unwrap().robot_size.unwrap();
            assert!((size.weight.unwrap() / library::LB - 115.0).abs() < 0.01, "{game} R103");
            assert!((size.weight_with_bumpers.unwrap() / library::LB - 135.0).abs() < 0.01, "{game} R408");
            assert!(lines(&r, Some(&size)).iter().all(|l| !l.over()));
            // a weighed total counts the same way, and over is over
            let mut heavy = r.clone();
            heavy.weighed_mass = Some(size.weight.unwrap() + out + 1.0);
            assert_eq!(lines(&heavy, Some(&size)).map(|l| l.over()), [true, false, false]);
        }
    }
}
