//! Configurable mechanism dimensions shared by the template editors.
use bevy_egui::egui::{self, RichText, Ui};
use library::units::Kind;
use model::templates::{Params, Rigging, Template};

use super::widgets::*;
use crate::state::AppState;

pub(super) fn template_fields(ui: &mut Ui, st: &AppState, t: &mut Template) -> bool {
    let len = st.unit(Kind::Length);
    let mass = st.unit(Kind::Mass);
    let ang = st.unit(Kind::Angle);
    let ratio = st.unit(Kind::Ratio);
    let lib = &st.lib;
    let mut ch = false;
    let count = |ui: &mut Ui, label: &str, v: &mut u32, lo: u32, hi: u32| row(ui, label, "", |ui| ui.add(egui::DragValue::new(v).range(lo..=hi)).changed());
    let deg = |v: &mut f64| *v * std::f64::consts::PI / 180.0;
    match &mut t.params {
        Params::Elevator { stages, travel, height, width, rigging, spool_diameter, motor, motors, ratio: r, carriage_mass, stage_mass } => {
            ch |= count(ui, "Moving stages", stages, 1, 4);
            ch |= num_row(ui, "Carriage travel", "How far the carriage goes, bottom to top", travel, Kind::Length, len);
            ch |= num_row(ui, "Fixed stage height", "", height, Kind::Length, len);
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            row(ui, "Rigging", "Cascade: each stage moves with the one below. Continuous: the carriage moves first.", |ui| {
                ch |= ui.radio_value(rigging, Rigging::Cascade, "Cascade").changed();
                ch |= ui.radio_value(rigging, Rigging::Continuous, "Continuous").changed();
            });
            ch |= num_row(ui, "Spool diameter", "Or the pulley's pitch diameter", spool_diameter, Kind::Length, len);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "el_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "Motor turns per spool turn", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Carriage mass", "With what it carries", carriage_mass, Kind::Mass, mass);
            ch |= num_row(ui, "Mass per stage", "", stage_mass, Kind::Mass, mass);
        }
        Params::Arm { length, width, mass: m, motor, motors, ratio: r, min_deg, max_deg, start_deg } | Params::Wrist { length, width, mass: m, motor, motors, ratio: r, min_deg, max_deg, start_deg } => {
            ch |= num_row(ui, "Length", "Pivot to tip", length, Kind::Length, len);
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "arm_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "Motor turns per arm turn", r, Kind::Ratio, ratio);
            for (label, v) in [("Lowest angle", min_deg), ("Highest angle", max_deg), ("Starts at", start_deg)] {
                let mut rad = deg(v);
                if num_row(ui, label, "0 is level and forward; up is positive", &mut rad, Kind::Angle, ang) { *v = rad.to_degrees(); ch = true; }
            }
        }
        Params::Telescope { travel, length, mass: m, motor, motors, ratio: r, spool_diameter } => {
            ch |= num_row(ui, "Travel", "", travel, Kind::Length, len);
            ch |= num_row(ui, "Length", "", length, Kind::Length, len);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "tel_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Spool diameter", "", spool_diameter, Kind::Length, len);
        }
        Params::Intake { width, height, ramp_deg, rollers, wheel, wheels_per_roller, motor, ratio: r, mass: m, deploy, deploy_ratio, pivot_inside, abreast } => {
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            ch |= num_row(ui, "Roller height", "From each roller's centre to the ramp: this sets the squeeze", height, Kind::Length, len);
            let mut rad = deg(ramp_deg);
            if num_row(ui, "Ramp angle", "How steeply the ramp climbs over the bumper", &mut rad, Kind::Angle, ang) { *ramp_deg = rad.to_degrees(); ch = true; }
            ch |= count(ui, "Rollers", rollers, 1, 2);
            row(ui, "Wheels", "What's on the rollers (D19: swap it here, or per roller)", |ui| ch |= wheel_pick(ui, "in_w", lib, wheel, 4.0));
            ch |= count(ui, "Wheels per roller", wheels_per_roller, 1, 8);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "in_m", lib, motor));
            ch |= num_row(ui, "Gear ratio", "Motor turns per roller turn", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            ch |= ui.checkbox(deploy, "Pivots out (a deploy motor)").changed();
            if *deploy {
                ch |= num_row(ui, "Deploy ratio", "", deploy_ratio, Kind::Ratio, ratio);
                ch |= num_row(ui, "Pivot behind the frame's front", "How far inside the frame it pivots, so it folds up inside. 0 pivots over the bumper instead.", pivot_inside, Kind::Length, len);
            }
            ch |= count(ui, "Pieces side by side", abreast, 1, 8);
            // the squeeze it puts on each piece
            if let Some(w) = lib.wheel(wheel) {
                for p in &lib.pieces {
                    let d = piece_diameter(p);
                    let sq = d + w.radius() - *height;
                    let c = if sq < 0.0 { BAD } else if sq < 0.003 { WARN } else { MUTED };
                    hint(ui, "");
                    ui.label(RichText::new(format!("Squeeze on {}: {}", p.name, library::units::format(sq, len))).color(c).size(12.0));
                }
            }
        }
        Params::Claw { width, gap, depth, open_plates, wheel, motor, ratio: r, mass: m } => {
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            ch |= num_row(ui, "Gap between rollers", "Smaller than the piece by the squeeze", gap, Kind::Length, len);
            ch |= num_row(ui, "Depth", "", depth, Kind::Length, len);
            ch |= ui.checkbox(open_plates, "Open side plates for through-scoring").changed();
            row(ui, "Wheels", "", |ui| ch |= wheel_pick(ui, "cl_w", lib, wheel, 2.0));
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "cl_m", lib, motor));
            ch |= num_row(ui, "Gear ratio", "", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            for p in &lib.pieces {
                let sq = piece_diameter(p) - *gap;
                ui.label(RichText::new(format!("Squeeze on {}: {}", p.name, library::units::format(sq, len))).color(if sq < 0.0 { BAD } else { MUTED }).size(12.0));
            }
        }
        Params::Shooter { wheel, width, motor, motors, ratio: r, hood_deg, mass: m, efficiency, gap } => {
            row(ui, "Flywheel wheels", "", |ui| ch |= wheel_pick(ui, "sh_w", lib, wheel, 4.0));
            ch |= num_row(ui, "Gap to the hood", "Where the piece goes through: smaller than the piece by the squeeze", gap, Kind::Length, len);
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "sh_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "", r, Kind::Ratio, ratio);
            let mut rad = deg(hood_deg);
            if num_row(ui, "Hood angle", "Launch angle above level", &mut rad, Kind::Angle, ang) { *hood_deg = rad.to_degrees(); ch = true; }
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            row(ui, "Exit speed share", "Piece speed over the wheel's surface speed (Concept)", |ui| ch |= ui.add(egui::DragValue::new(efficiency).speed(0.01).range(0.1..=1.0)).changed());
        }
        Params::Turret { radius, motor, ratio: r, mass: m, range_deg } => {
            ch |= num_row(ui, "Radius", "", radius, Kind::Length, len);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "tu_m", lib, motor));
            ch |= num_row(ui, "Gear ratio", "", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            let mut rad = deg(range_deg);
            if num_row(ui, "Range", "", &mut rad, Kind::Angle, ang) { *range_deg = rad.to_degrees(); ch = true; }
        }
        Params::Climber { length, motor, motors, ratio: r, mass: m } => {
            ch |= num_row(ui, "Arm length", "", length, Kind::Length, len);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "cb_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
        }
        Params::FourBar { length, spacing, width, mass: m, motor, motors, ratio: r, min_deg, max_deg, start_deg } => {
            ch |= num_row(ui, "Bar length", "", length, Kind::Length, len);
            ch |= num_row(ui, "Between the bars", "How far the upper bars are above the lower ones", spacing, Kind::Length, len);
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "fb_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "Motor turns per bar turn", r, Kind::Ratio, ratio);
            for (label, v) in [("Lowest angle", min_deg), ("Highest angle", max_deg), ("Starts at", start_deg)] { ch |= deg_row(ui, label, "0 is level and forward; up is positive", v, ang); }
        }
        Params::Hopper { length, width, height, front, mouth, floor_deg, wall, lid, material, piece, rollers, wheel, motor, ratio: r } => {
            ch |= num_row(ui, "Length", "Inside, front to back", length, Kind::Length, len);
            ch |= num_row(ui, "Width", "Inside, side to side", width, Kind::Length, len);
            ch |= num_row(ui, "Wall height", "", height, Kind::Length, len);
            ch |= num_row(ui, "Front wall height", "0 leaves the front open", front, Kind::Length, len);
            ch |= num_row(ui, "Opening at the back", "Where pieces leave, under the back wall. 0 closes it.", mouth, Kind::Length, len);
            ch |= deg_row(ui, "Floor slope", "The floor drops toward the back", floor_deg, ang);
            row(ui, "Panels", "", |ui| ch |= material_pick(ui, "ho_mat", lib, material));
            ch |= num_row(ui, "Panel thickness", "", wall, Kind::Length, len);
            ch |= ui.checkbox(lid, "Lid").changed();
            ch |= num_row(ui, "Piece size", "How wide a piece is: sets how many fit", piece, Kind::Length, len);
            ch |= count(ui, "Floor rollers", rollers, 0, 12);
            if *rollers > 0 {
                row(ui, "Wheels", "", |ui| ch |= wheel_pick(ui, "ho_w", lib, wheel, 2.0));
                row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "ho_m", lib, motor));
                ch |= num_row(ui, "Gear ratio", "", r, Kind::Ratio, ratio);
            }
        }
        Params::Indexer { length, width, gap, rollers, wheel, motor, ratio: r, mass: m, piece } => {
            ch |= num_row(ui, "Length", "", length, Kind::Length, len);
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            ch |= num_row(ui, "Gap", "From the plate to the rollers: smaller than the piece by the squeeze", gap, Kind::Length, len);
            ch |= num_row(ui, "Piece size", "How wide a piece is: sets how many fit", piece, Kind::Length, len);
            ch |= count(ui, "Rollers", rollers, 1, 12);
            row(ui, "Wheels", "", |ui| ch |= wheel_pick(ui, "ix_w", lib, wheel, 2.0));
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "ix_m", lib, motor));
            ch |= num_row(ui, "Gear ratio", "", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
        }
        Params::Hook { travel, length, mass: m, motor, motors, ratio: r, spool_diameter } => {
            ch |= num_row(ui, "Reach up", "How far the hook slides out", travel, Kind::Length, len);
            ch |= num_row(ui, "Length", "The tubes, folded down", length, Kind::Length, len);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "hk_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "Motor turns per spool turn", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Spool diameter", "", spool_diameter, Kind::Length, len);
        }
        Params::Panel { length, width, thickness, material } => {
            ch |= num_row(ui, "Length", "", length, Kind::Length, len);
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            ch |= num_row(ui, "Thickness", "", thickness, Kind::Length, len);
            row(ui, "Material", "", |ui| ch |= material_pick(ui, "pa_mat", lib, material));
        }
        Params::Tube { length, size, wall, material } => {
            ch |= num_row(ui, "Length", "", length, Kind::Length, len);
            ch |= num_row(ui, "Size", "Across the square", size, Kind::Length, len);
            ch |= num_row(ui, "Wall thickness", "", wall, Kind::Length, len);
            row(ui, "Material", "", |ui| ch |= material_pick(ui, "tb_mat", lib, material));
        }
        Params::Roller { width, wheel, wheels, motor, ratio: r, reverse, mass: m } => {
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            row(ui, "Wheels", "", |ui| ch |= wheel_pick(ui, "ro_w", lib, wheel, 2.0));
            ch |= count(ui, "How many wheels", wheels, 1, 12);
            let mut driven = !motor.is_empty();
            if ui.checkbox(&mut driven, "Has a motor").on_hover_text("Without one it's an idler: it turns when a piece pushes it").changed() {
                *motor = if driven { "kraken-x44-foc".into() } else { String::new() };
                ch = true;
            }
            if driven {
                row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "ro_m", lib, motor));
                ch |= num_row(ui, "Gear ratio", "Motor turns per roller turn", r, Kind::Ratio, ratio);
                ch |= ui.checkbox(reverse, "Turns the other way").changed();
            }
            ch |= num_row(ui, "Mass", "The shaft, bearings and motor", m, Kind::Mass, mass);
        }
        Params::Pivot { width, mass: m, motor, motors, ratio: r, min_deg, max_deg, start_deg } => {
            ch |= num_row(ui, "Width", "", width, Kind::Length, len);
            row(ui, "Motor", "", |ui| ch |= motor_pick(ui, "pv_m", lib, motor));
            ch |= count(ui, "Motors", motors, 1, 4);
            ch |= num_row(ui, "Gear ratio", "Motor turns per pivot turn", r, Kind::Ratio, ratio);
            ch |= num_row(ui, "Mass", "", m, Kind::Mass, mass);
            for (label, v) in [("Lowest angle", min_deg), ("Highest angle", max_deg), ("Starts at", start_deg)] { ch |= deg_row(ui, label, "What rides on it turns this far; up is positive", v, ang); }
        }
    }
    ch
}

/// An angle the template keeps in degrees.
fn deg_row(ui: &mut Ui, label: &str, help: &str, v: &mut f64, unit: &'static library::units::Unit) -> bool {
    let mut rad = v.to_radians();
    let ch = num_row(ui, label, help, &mut rad, Kind::Angle, unit);
    if ch { *v = rad.to_degrees(); }
    ch
}

pub(super) fn piece_diameter(p: &library::Piece) -> f64 {
    use library::{PieceShape, IN};
    match p.shape { PieceShape::Sphere { d_in } => d_in * IN, PieceShape::Tube { outer_d_in, .. } => outer_d_in * IN, PieceShape::Cylinder { d_in, .. } => d_in * IN, PieceShape::Box { z_in, .. } => z_in * IN }
}
