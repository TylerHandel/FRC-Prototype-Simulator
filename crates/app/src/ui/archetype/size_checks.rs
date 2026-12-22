use std::collections::HashMap;

use bevy_egui::egui::{Color32, RichText, Ui};
use model::{Id, Pose};
use sim::size::{EPS, FACES, Limits, Measurements};

use super::{AppState, Selection};

pub(super) struct Guides {
    pub limits: Limits,
    pub floor: f64,
}

pub(super) fn panel(ui: &mut Ui, st: &mut AppState, poses: &HashMap<Id, Pose>, start: bool) -> Option<Guides> {
    let profile = match st.game(false) {
        Ok(game) => {
            game.pack.robot_size.clone().ok_or_else(|| "This game pack has no robot size limits.".to_owned())
        }
        Err(e) => Err(e.clone()),
    };
    let m = Measurements::measure(&st.project().robot, &st.lib, poses);
    let limits = profile.as_ref().ok().map(|p| Limits::for_pose(p, start));
    let mode = if start { "Starting limits" } else { "Operating limits" };
    let warning = Color32::from_rgb(255, 180, 102);
    let (label, color) = match limits {
        Some(l) if l.fits(&m) => (format!("{mode} · Within modeled limits"), ui.visuals().text_color()),
        Some(_) => (format!("{mode} · Over limit"), warning),
        None => ("Size checks · Limits unavailable".into(), ui.visuals().weak_text_color()),
    };
    let open = st.assembly.show_limits;
    let action = if open { "Hide details" } else { "Show details" };
    if ui.button(RichText::new(format!("{label}    ·    {action}")).color(color)).clicked() {
        st.assembly.show_limits = !open;
    }
    if !st.assembly.show_limits {
        return None;
    }
    let unit = st.unit(library::units::Kind::Length);
    let format = |v| library::units::format(v, unit);
    let mut select = None;
    ui.group(|ui| {
        let mut row = |ui: &mut Ui, name: &str, measured: f64, max: Option<f64>, owner: Option<Id>| {
            let mut text = format!("{name}   {}", format(measured));
            if let Some(max) = max {
                text.push_str(&format!(" / {}", format(max)));
                if measured > max + EPS {
                    let part =
                        owner.and_then(|id| st.project().robot.mechanism(id)).map_or("Chassis", |m| &m.name);
                    ui.horizontal_wrapped(|ui| {
                        ui.colored_label(warning, format!("{text}   ({} over)", format(measured - max)));
                        if ui.link(part).on_hover_text("Select in the drawing").clicked() {
                            select = Some(owner.map_or(Selection::Robot, Selection::Mechanism));
                        }
                    });
                    return;
                }
            }
            ui.label(text);
        };
        row(ui, "Chassis perimeter", m.perimeter, limits.map(|l| l.perimeter), None);
        row(ui, "Height", m.height(), limits.and_then(|l| l.height), m.top.owner.or(m.below_floor.owner));
        if m.extended() == 0 {
            row(ui, "Side extension", 0.0, limits.map(|l| l.extension), None);
        } else {
            for (face, p) in FACES.iter().zip(&m.sides).filter(|(_, p)| p.metres > EPS) {
                row(ui, &format!("{face} extension"), p.metres, limits.map(|l| l.extension), p.owner);
            }
            let longest_side = m.sides.iter().map(|s| s.metres).fold(0.0, f64::max);
            if m.reach.metres > longest_side + EPS {
                row(ui, "Corner reach", m.reach.metres, limits.map(|l| l.extension), m.reach.owner);
            }
        }
        if limits.is_some_and(|l| l.one_side) && m.extended() > 1 {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(warning, format!("{} sides extend at once. This game allows one.", m.extended()));
                for (face, p) in FACES.iter().zip(&m.sides).filter(|(_, p)| p.metres > EPS) {
                    let part =
                        p.owner.and_then(|id| st.project().robot.mechanism(id)).map_or("Chassis", |m| &m.name);
                    if ui.link(format!("{face} · {part}")).clicked() {
                        select = Some(p.owner.map_or(Selection::Robot, Selection::Mechanism));
                    }
                }
            });
        }
        ui.horizontal_wrapped(|ui| {
            if limits.is_some() {
                ui.weak("Dashed lines show the limits. Reach excludes bumpers.");
            } else {
                ui.weak("Reach excludes bumpers.");
            }
            match &profile {
                Ok(p) if !p.source.is_empty() => {
                    ui.hyperlink_to("Season manual", &p.source);
                }
                Ok(_) => {}
                Err(e) => {
                    ui.label(e);
                }
            }
        });
    });
    if let Some(sel) = select {
        st.sel = sel;
    }
    limits.map(|limits| Guides { limits, floor: -m.below_floor.metres })
}

#[cfg(test)]
mod tests {
    use super::*;
    use library::Library;

    /// Every match starter starts legal for its game (its starting limits, in its starting pose)
    /// and keeps to the operating limits at each of its presets. The elevator starter is the known
    /// exception, in docs/SPEC.md's gaps: its fixed intake starts 17 in. outside the frame
    /// perimeter, and its claw 7 in.
    #[test]
    fn starters_start_inside_their_games_limits() {
        let lib = Library::builtin();
        for (name, _, p) in crate::projects::starters() {
            let r = &p.robot;
            if r.drivetrain.is_none() || name.starts_with("Elevator") { continue; }
            let size = sim::game::GamePack::builtin(&p.game).unwrap().robot_size.unwrap();
            let start = Measurements::measure(r, &lib, &super::super::drawing::pose_map_for_tests(r, super::super::Preview::Start, None));
            assert!(Limits::for_pose(&size, true).fits(&start), "{name} starts outside {}'s starting limits", p.game);
            for preset in &r.controls.presets {
                let m = Measurements::measure(r, &lib, &super::super::drawing::pose_map_for_tests(r, super::super::Preview::Start, Some(preset)));
                assert!(Limits::for_pose(&size, false).fits(&m), "{name}'s {} preset is outside the operating limits", preset.name);
            }
        }
    }

}
