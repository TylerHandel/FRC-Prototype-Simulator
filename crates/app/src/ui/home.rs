//! Home: start a project from a starting point, or open one.
use bevy_egui::egui::{self, RichText, Ui};

use super::widgets::*;
use crate::state::AppState;

pub fn show(ui: &mut Ui, st: &mut AppState) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.add_space(16.0);
        ui.vertical_centered(|ui| {
            ui.heading(RichText::new("FRC Prototype Simulator").size(28.0).color(ACCENT));
        });
        ui.add_space(16.0);
        ui.columns(2, |cols| {
            let ui = &mut cols[0];
            heading(ui, "New robot");
            ui.horizontal(|ui| { ui.label("Name"); ui.text_edit_singleline(&mut st.new_name); });
            if st.games.is_empty() { st.list_games(); }
            if st.new_game.is_empty() { st.new_game = st.games.iter().map(|g| &g.0).find(|g| *g == "rebuilt-2026").or(st.games.first().map(|g| &g.0)).cloned().unwrap_or_default(); }
            ui.horizontal_wrapped(|ui| {
                ui.label("Game");
                for (id, name, _) in &st.games { ui.selectable_value(&mut st.new_game, id.clone(), name); }
            });
            if card(ui, "Start with a drivetrain", "A swerve base with bumpers. Then pick what it should do, and add what does it.") {
                let mut p = model::Project::new("My robot");
                p.game = st.new_game.clone();
                start(st, p);
            }
            if card(ui, "From CAD", "Bring your robot in from an Onshape link or a STEP file.") {
                let mut p = model::Project::new("CAD robot");
                p.game = st.new_game.clone();
                p.robot.drivetrain = Some(model::Drivetrain::default());
                start(st, p);
                st.ws = crate::state::Workspace::Rig;
            }
            heading(ui, "Or start from an example");
            for x in crate::projects::starters() {
                if x.game.is_some_and(|g| g != st.new_game) { continue; }
                let picked = picture_card(ui, x.title, x.about, |ui, rect| super::build::portrait(ui, rect, x.title, &st.lib, || (x.make)().robot));
                if picked { start(st, (x.make)()); }
            }

            let ui = &mut cols[1];
            heading(ui, "Open");
            let recent = st.settings.recent.clone();
            if recent.is_empty() { hint(ui, "Projects you open show up here."); }
            for d in recent {
                let name = d.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
                let exists = d.join(crate::projects::FILE).exists();
                ui.add_enabled_ui(exists, |ui| {
                    if card(ui, &name, &d.display().to_string()) { st.open(d.clone()); }
                });
            }
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                #[cfg(any(windows, target_os = "macos"))]
                if ui.button("Open a project folder...").clicked() {
                    if let Some(d) = rfd::FileDialog::new().set_directory(&st.settings.projects_dir).pick_folder() { st.open(d); }
                }
                #[cfg(not(any(windows, target_os = "macos")))]
                {
                    let id = egui::Id::new("open_path");
                    let mut path: String = ui.data_mut(|d| d.get_temp(id)).unwrap_or_default();
                    ui.label("Folder");
                    ui.text_edit_singleline(&mut path);
                    if ui.button("Open").clicked() { st.open(path.clone().into()); }
                    ui.data_mut(|d| d.insert_temp(id, path));
                }
            });
            hint(ui, &format!("New projects are saved in {}", st.settings.projects_dir.display()));
            heading(ui, "Settings");
            ui.horizontal(|ui| {
                ui.label("Units");
                let mut imp = st.settings.imperial();
                if ui.radio_value(&mut imp, true, "inches and pounds").changed() || ui.radio_value(&mut imp, false, "millimetres and kilograms").changed() {
                    st.settings.units = if imp { "imperial".into() } else { "metric".into() };
                    st.settings.save();
                }
            });
            ui.checkbox(&mut st.settings.field_relative, "Drive field-relative on the Field (from the driver's point of view)");
            ui.add_space(8.0);
            hint(ui, &format!("Version {}", crate::update::current_version()));
        });
    });
}

fn start(st: &mut AppState, mut p: model::Project) {
    if !st.new_name.trim().is_empty() {
        p.name = st.new_name.trim().into();
        p.robot.name = p.name.clone();
    }
    st.start_new(p);
}
