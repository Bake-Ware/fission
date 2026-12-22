//! The KNOBS panel: a slider for each of the design's knobs, shown when it
//! has any. A turn that the design can't follow says why and goes back.

use eframe::egui::{self, RichText};
use fission_model::knobs::with_unit;
use fission_model::{Document, KnobState};

use super::theme;
use crate::app::FissionApp;
use crate::worker::RegenResult;

#[derive(Default)]
pub struct KnobPanel {
    turn: Option<Turn>,
    /// Why the last turn didn't take.
    message: Option<String>,
}

/// Knobs being turned, from the first change until a build of where they
/// stopped has shown it works.
struct Turn {
    /// The design before it, for undo (taken once undo has it).
    before: Option<Document>,
    /// The last value that built: where a refused one goes back to.
    good: Document,
    /// What didn't build before the turn either.
    known: Vec<String>,
    /// The knob and value being tried, for messages.
    what: String,
    held: bool,
    refused: bool,
}

pub fn show(app: &mut FissionApp, ctx: &egui::Context, viewport: egui::Rect) {
    let knobs = app.doc.knobs();
    if knobs.is_empty() || app.sketch.is_some() || app.editing.is_some() {
        app.settle_knobs();
        return;
    }
    let mut turned: Option<(String, f64)> = None;
    let mut held = false;
    egui::Window::new(RichText::new("KNOBS").strong())
        .id(egui::Id::new("knobs"))
        .resizable(false)
        .default_width(300.0)
        .default_pos(viewport.min + egui::vec2(12.0, 12.0))
        .show(ctx, |ui| {
            let mut group = "";
            egui::Grid::new("knob_grid").num_columns(3).spacing([8.0, 5.0]).show(ui, |ui| {
                for k in &knobs {
                    if k.group != group {
                        group = &k.group;
                        ui.label(RichText::new(group).small().color(theme::muted()));
                        ui.end_row();
                    }
                    if let Some(v) = row(ui, k, &mut held) {
                        turned = Some((k.name.clone(), v));
                    }
                    ui.end_row();
                }
            });
            if let Some(message) = &app.knobs.message {
                ui.set_max_width(320.0);
                ui.label(RichText::new(message).small().color(theme::error()));
            }
        });
    if let Some((name, value)) = turned {
        app.turn_knob(&name, value);
    }
    if let Some(turn) = &mut app.knobs.turn {
        turn.held = held;
        if !held && !app.regen_busy() {
            app.finish_turn();
        }
    }
}

/// One knob's row; the value it was turned to.
fn row(ui: &mut egui::Ui, k: &KnobState, held: &mut bool) -> Option<f64> {
    ui.label(&k.label).on_hover_text(&k.name);
    let was = k.value.unwrap_or(k.min);
    let usable = k.problem.is_none() || k.value.is_some_and(|v| k.check(v).is_err() && k.min < k.max);
    let mut value = was;
    ui.add_enabled_ui(usable, |ui| {
        let range = if k.min < k.max { k.min..=k.max } else { was..=was };
        ui.spacing_mut().slider_width = 170.0;
        let slider = ui.add(egui::Slider::new(&mut value, range).step_by(k.step.max(0.0)).show_value(false));
        *held |= slider.dragged() || slider.is_pointer_button_down_on();
    });
    ui.add_enabled_ui(usable, |ui| {
        // Typed values count when finished, and may be off the steps.
        let speed = if k.step > 0.0 { k.step / 4.0 } else { (k.max - k.min) / 400.0 };
        let unit = if k.unit().is_empty() { String::new() } else { format!(" {}", k.unit()) };
        let mut typed = value;
        let field = ui.add(egui::DragValue::new(&mut typed).speed(speed).max_decimals(3).suffix(unit).update_while_editing(false));
        *held |= field.dragged();
        if field.changed() {
            // Dragging stops at the ends and lands on steps; typing is taken at its word.
            value = if field.dragged() { on_step(k, typed) } else { typed };
        }
    });
    if let Some(problem) = &k.problem {
        ui.label(RichText::new("⚠").color(theme::error())).on_hover_text(problem);
    }
    // Not the slider's own rounding to a step.
    ((value - was).abs() > 1e-9 * (1.0 + was.abs())).then_some(value)
}

fn on_step(k: &KnobState, v: f64) -> f64 {
    let v = v.clamp(k.min, k.max);
    if k.step > 0.0 { (k.min + ((v - k.min) / k.step).round() * k.step).min(k.max) } else { v }
}

impl FissionApp {
    /// Turn a knob and rebuild. A value it can't have changes nothing.
    pub fn turn_knob(&mut self, name: &str, value: f64) {
        let was = self.doc.clone();
        let text = self.doc.knob(name).map_or(String::new(), |k| with_unit(value, k.quantity));
        match self.doc.set_knob(name, &text) {
            Ok(k) => {
                self.knobs.message = None;
                if self.doc == was {
                    return;
                }
                let known = self.known_problems();
                let turn = self.knobs.turn.get_or_insert_with(|| Turn { before: Some(was.clone()), good: was, known, what: String::new(), held: false, refused: false });
                turn.what = format!("{} at {}", k.label, with_unit(value, k.quantity));
                turn.refused = false;
                self.changed();
            }
            Err(e) => self.knobs.message = Some(e),
        }
    }

    /// What already doesn't build in the design on screen.
    fn known_problems(&self) -> Vec<String> {
        let failed = |(f, s): (&fission_model::Feature, &fission_model::FeatureStatus)| match s {
            fission_model::FeatureStatus::Error(e) => Some(format!("{}: {e}", f.name)),
            _ => None,
        };
        self.doc.features.iter().zip(&self.status).filter_map(failed).chain(self.scene_error.clone()).collect()
    }

    /// A rebuild of `doc` came back: whether to show it. One that a turned
    /// knob broke is kept off the screen.
    pub(crate) fn knobs_built(&mut self, doc: &Document, result: &RegenResult) -> bool {
        let Some(turn) = &mut self.knobs.turn else { return true };
        match crate::knobs::problems(doc, result).into_iter().find(|p| !turn.known.contains(p)) {
            None => {
                turn.good = doc.clone();
                true
            }
            Some(problem) => {
                turn.refused = self.doc == *doc;
                self.knobs.message = Some(format!("{} can't be built, so the model stays as it was. {problem}", turn.what));
                false
            }
        }
    }

    /// The turn is over and what it came to is built, or refused.
    fn finish_turn(&mut self) {
        let Some(turn) = self.knobs.turn.take() else { return };
        if turn.refused {
            self.doc = turn.good;
            self.changed();
        }
        if let Some(before) = turn.before.filter(|b| *b != self.doc) {
            self.history.record(before);
        }
    }

    /// Something else is about to change or save the design: put the turn
    /// so far in the undo history first.
    pub fn settle_knobs(&mut self) {
        if let Some(before) = self.knobs.turn.as_mut().and_then(|t| t.before.take()) {
            if before != self.doc {
                self.history.record(before);
            }
        }
    }
}
