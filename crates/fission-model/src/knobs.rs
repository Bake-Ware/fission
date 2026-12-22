//! Knobs: the few user parameters a design wants turned, each with a label
//! in its user's terms ("Wrist width"), a range, a step and a group.
//!
//! A knob is a user parameter with a [`Knob`] on it. Whoever makes the
//! design decides what its knobs are and how far each may go; whoever tweaks
//! it only sees those.
//!
//! ```ron
//! parameters: [
//!     (name: "wrist", expression: "64 mm", knob: Some((label: "Wrist width", min: 52, max: 80, step: 1, group: "Fit"))),
//! ],
//! ```

use serde::{Deserialize, Serialize};

use crate::expr::{evaluate, evaluate_with, names_in, Quantity};
use crate::{Document, Parameter};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Knob {
    /// What it's called, in the user's terms (empty: the parameter's name).
    #[serde(default)]
    pub label: String,
    /// How far it goes, in mm, degrees or a plain number.
    pub min: f64,
    pub max: f64,
    /// What the slider moves by (0: smoothly). Typed values may fall
    /// between steps, except for a count's.
    #[serde(default)]
    pub step: f64,
    /// The heading it's listed under (may be empty).
    #[serde(default)]
    pub group: String,
}

/// A knob as it stands: what it is, and its parameter's value now.
#[derive(Clone, Debug, PartialEq)]
pub struct KnobState {
    /// The parameter it turns.
    pub name: String,
    pub label: String,
    pub group: String,
    pub quantity: Quantity,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    /// None when the parameter's expression can't be worked out.
    pub value: Option<f64>,
    /// What's wrong with it, if anything.
    pub problem: Option<String>,
}

impl KnobState {
    /// `mm`, `deg`, or nothing for a count.
    pub fn unit(&self) -> &'static str {
        unit(self.quantity)
    }

    fn range(&self) -> String {
        format!("it goes from {} to {}", with_unit(self.min, self.quantity), with_unit(self.max, self.quantity))
    }

    /// Why `value` can't be set, if it can't.
    pub fn check(&self, value: f64) -> Result<(), String> {
        let slack = 1e-9 * (1.0 + self.max.abs().max(self.min.abs()));
        if !(value >= self.min - slack && value <= self.max + slack) {
            return Err(format!("{} can't be {}: {}", self.label, with_unit(value, self.quantity), self.range()));
        }
        let steps = (value - self.min) / self.step;
        if self.quantity == Quantity::Count && self.step > 0.0 && (steps - steps.round()).abs() > 1e-6 {
            return Err(format!("{} can't be {}: {} in steps of {}", self.label, plain(value), self.range(), plain(self.step)));
        }
        Ok(())
    }
}

fn unit(q: Quantity) -> &'static str {
    match q {
        Quantity::Length => "mm",
        Quantity::Angle => "deg",
        Quantity::Count => "",
    }
}

/// A number without a slider's rounding noise.
fn plain(v: f64) -> String {
    let v = (v * 1e6).round() / 1e6;
    format!("{}", if v == 0.0 { 0.0 } else { v })
}

/// `12.5 mm`: as shown, and as written into a parameter.
pub fn with_unit(v: f64, q: Quantity) -> String {
    format!("{} {}", plain(v), unit(q)).trim_end().to_string()
}

impl Document {
    /// Every knob, in the order the parameters are in.
    pub fn knobs(&self) -> Vec<KnobState> {
        let values = self.parameter_values();
        let mut out: Vec<KnobState> = Vec::new();
        for p in &self.parameters {
            let Some(knob) = &p.knob else { continue };
            let label = if knob.label.trim().is_empty() { p.name.clone() } else { knob.label.trim().to_string() };
            let value = match &values {
                Ok(v) => v.get(&p.name).copied(),
                Err(_) => evaluate(&p.expression, p.quantity).ok(),
            };
            let mut state = KnobState {
                name: p.name.clone(),
                label,
                group: knob.group.trim().to_string(),
                quantity: p.quantity,
                min: knob.min,
                max: knob.max,
                step: knob.step,
                value,
                problem: None,
            };
            state.problem = if !(knob.min.is_finite() && knob.max.is_finite() && knob.min < knob.max) {
                Some(format!("its range is empty ({} to {})", knob.min, knob.max))
            } else if !(knob.step >= 0.0 && knob.step <= knob.max - knob.min) {
                Some(format!("its step ({}) doesn't fit its range", knob.step))
            } else if !names_in(&p.expression).is_empty() {
                Some(format!("its value follows \"{}\"; a knob's own value has to be a plain one", p.expression))
            } else if let Some(other) = out.iter().find(|o| o.label.eq_ignore_ascii_case(&state.label)) {
                Some(format!("'{}' has the same label", other.name))
            } else {
                match (value, &values) {
                    (Some(v), _) => state.check(v).err(),
                    (None, Err(e)) => Some(e.clone()),
                    (None, Ok(_)) => Some("it has no value".into()),
                }
            };
            out.push(state);
        }
        out
    }

    /// The knob called `name`: its parameter's name, or its label in any case.
    pub fn knob(&self, name: &str) -> Result<KnobState, String> {
        let name = name.trim();
        let knobs = self.knobs();
        if let Some(k) = knobs.iter().find(|k| k.name == name).or_else(|| knobs.iter().find(|k| k.label.eq_ignore_ascii_case(name))) {
            return Ok(k.clone());
        }
        let names: Vec<&str> = knobs.iter().map(|k| k.name.as_str()).collect();
        Err(match names.as_slice() {
            [] => format!("no knob named '{name}': this design has none"),
            names => format!("no knob named '{name}' (knobs: {})", names.join(", ")),
        })
    }

    /// Turn a knob to what `text` says (`62`, `2.5 in`), and every feature
    /// value with it. A value it can't have, or that leaves an expression
    /// somewhere with no value, is an error, and the document stays as it was.
    pub fn set_knob(&mut self, name: &str, text: &str) -> Result<KnobState, String> {
        let knob = self.knob(name)?;
        if let Some(problem) = &knob.problem {
            // A value out of range is what setting it can put right.
            if knob.value.is_none_or(|v| knob.check(v).is_ok()) || !(knob.min < knob.max) {
                return Err(format!("{} can't be set: {problem}", knob.label));
            }
        }
        let value = evaluate_with(text, knob.quantity, &|_| None).map_err(|e| format!("{}: '{}': {e}", knob.label, text.trim()))?;
        knob.check(value)?;
        let mut next = self.clone();
        // What was wrong already isn't this knob's doing.
        let before = next.apply_expressions();
        let at = next.parameters.iter().position(|p| p.name == knob.name).ok_or("no such parameter")?;
        next.parameters[at].expression = with_unit(value, knob.quantity);
        if let Some(new) = next.apply_expressions().into_iter().find(|p| !before.contains(p)) {
            return Err(format!("{} can't be {}: {new}", knob.label, with_unit(value, knob.quantity)));
        }
        *self = next;
        self.knob(&knob.name)
    }
}

/// `text`, a design file, with the expressions of the parameters in
/// `wanted` that differ put in place, keeping its comments and layout.
/// None when that can't be done safely (then write the document out whole).
pub fn edit_expressions(text: &str, wanted: &Document) -> Option<String> {
    let was = Document::from_ron(text).ok()?;
    if was.parameters.len() != wanted.parameters.len() {
        return None;
    }
    let mut text = text.to_string();
    let mut expected = was.clone();
    for (i, (old, new)) in was.parameters.iter().zip(&wanted.parameters).enumerate() {
        if old.expression == new.expression {
            continue;
        }
        expected.parameters[i].expression = new.expression.clone();
        // Try each place that looks like it; the parser has the last word.
        text = places(&text, old).into_iter().find_map(|(from, to)| {
            let edited = format!("{}{}{}", &text[..from], ron::to_string(&new.expression).ok()?, &text[to..]);
            (Document::from_ron(&edited).ok()? == expected).then_some(edited)
        })?;
    }
    Some(text)
}

/// Byte ranges in `text` that hold a string equal to `parameter`'s expression.
fn places(text: &str, parameter: &Parameter) -> Vec<(usize, usize)> {
    let Ok(quoted) = ron::to_string(&parameter.expression) else { return Vec::new() };
    text.match_indices(&quoted).map(|(at, s)| (at, at + s.len())).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const DESIGN: &str = r#"// A plate that fits a wrist.
(
    name: "T", marker: 1,
    features: [(name: "Pad", kind: Extrude(
        sketch: Rect(plane: XY, offset: 0.0, center: (0.0, 0.0), size: (60.0, 20.0)), distance: 4.0, symmetric: false, operation: NewBody),
        exprs: { "profile_width": "wrist", "distance": "sqrt(depth - 1)" })],
    parameters: [
        // How wide the arm is; "60 mm" fits most.
        (name: "wrist", expression: "60 mm", knob: Some((label: "Wrist width", min: 50, max: 80, step: 0.5, group: "Fit"))),
        (name: "depth", expression: "17", knob: Some((min: 0, max: 40))),
        (name: "ribs", expression: "3", quantity: Count, knob: Some((label: "Ribs", min: 1, max: 9, step: 2))),
        (name: "half", expression: "wrist / 2"),
    ],
)"#;

    fn design() -> Document {
        Document::from_ron(DESIGN).unwrap()
    }

    #[test]
    fn knobs_are_listed_with_values_in_the_users_terms() {
        let knobs = design().knobs();
        assert_eq!(knobs.iter().map(|k| (k.name.as_str(), k.label.as_str(), k.value.unwrap(), k.unit())).collect::<Vec<_>>(), [
            ("wrist", "Wrist width", 60.0, "mm"),
            ("depth", "depth", 17.0, "mm"),
            ("ribs", "Ribs", 3.0, ""),
        ]);
        assert!(knobs.iter().all(|k| k.problem.is_none()), "{knobs:?}");
        assert_eq!(knobs[0].group, "Fit");
        // They survive the file, and parameters without one don't grow one.
        let text = design().to_ron().unwrap();
        assert_eq!(Document::from_ron(&text).unwrap(), design());
        assert_eq!(text.matches("knob:").count(), 3);
    }

    #[test]
    fn a_knob_sets_its_parameter_and_what_follows_it() {
        let mut doc = design();
        // By label or by name, in any unit.
        assert_eq!(doc.set_knob("wrist WIDTH", "3 in").unwrap().value, Some(76.2));
        assert_eq!(doc.parameters[0].expression, "76.2 mm");
        doc.set_knob("ribs", "5").unwrap();
        assert_eq!(doc.parameters[2].expression, "5");
        let mut kind = doc.features[0].kind.clone();
        let width = kind.values_mut().iter().find(|v| v.0 == "profile_width").unwrap().3.get();
        assert_eq!(width, 76.2);
    }

    #[test]
    fn values_a_knob_cannot_have_leave_the_design_alone() {
        let mut doc = design();
        doc.apply_expressions();
        let was = doc.clone();
        let mut refuse = |name: &str, text: &str| {
            let e = doc.set_knob(name, text).unwrap_err();
            assert_eq!(doc, was);
            e
        };
        assert_eq!(refuse("wrist", "90"), "Wrist width can't be 90 mm: it goes from 50 mm to 80 mm");
        assert_eq!(refuse("ribs", "4"), "Ribs can't be 4: it goes from 1 to 9 in steps of 2");
        assert!(refuse("wrist", "wide").contains("'wide'"));
        assert!(refuse("wrist", "20 deg").starts_with("Wrist width: '20 deg'"));
        // In range, but the pad's thickness has no value there.
        let e = refuse("depth", "0.5");
        assert!(e.starts_with("depth can't be 0.5 mm: Pad distance: "), "{e}");
        assert_eq!(refuse("elbow", "1"), "no knob named 'elbow' (knobs: wrist, depth, ribs)");
        assert!(Document::default().set_knob("x", "1").unwrap_err().contains("has none"));
    }

    #[test]
    fn badly_made_knobs_say_what_is_wrong() {
        let problem = |edit: fn(&mut Document)| {
            let mut doc = design();
            edit(&mut doc);
            doc.knobs()[0].problem.clone().unwrap_or_default()
        };
        assert!(problem(|d| d.parameters[0].knob.as_mut().unwrap().max = 40.0).contains("range is empty"));
        assert!(problem(|d| d.parameters[0].knob.as_mut().unwrap().step = -1.0).contains("step"));
        assert!(problem(|d| d.parameters[0].expression = "depth * 4".into()).contains("follows \"depth * 4\""));
        assert!(problem(|d| d.parameters[0].expression = "49".into()).contains("goes from 50 mm"));
        // Out of range in the file: setting it puts it right.
        let mut doc = design();
        doc.parameters[0].expression = "49".into();
        assert!(doc.set_knob("wrist", "55").unwrap().problem.is_none());
        // One whose value follows others can't be set over them.
        doc.parameters[0].expression = "depth * 4".into();
        assert!(doc.set_knob("wrist", "55").is_err());
    }

    #[test]
    fn saving_a_knob_keeps_the_files_comments_and_layout() {
        let mut doc = design();
        doc.set_knob("wrist", "62.5").unwrap();
        doc.set_knob("ribs", "7").unwrap();
        // The comment quotes the same value first; it stays.
        let edited = edit_expressions(DESIGN, &doc).unwrap();
        assert_eq!(edited, DESIGN.replacen("expression: \"60 mm\"", "expression: \"62.5 mm\"", 1).replacen("expression: \"3\"", "expression: \"7\"", 1));
        // Another parameter list altogether isn't an edit of this file.
        assert!(edit_expressions(DESIGN, &Document::default()).is_none());
    }
}
