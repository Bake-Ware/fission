//! User parameters (Fusion's Change Parameters) and the expressions that
//! tie feature values and sketch dimensions to them.
//!
//! A feature keeps plain numbers in its fields; when a value was typed as an
//! expression that names a parameter (`width/2`), the text is kept in
//! [`Feature::exprs`](crate::Feature) under the field's key, and
//! [`Document::apply_expressions`] re-evaluates it whenever parameters change.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::expr::{evaluate_with, names_in, Quantity};
use crate::{Document, FeatureKind, PatternKind};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Parameter {
    pub name: String,
    pub expression: String,
    #[serde(default = "length")]
    pub quantity: Quantity,
    #[serde(default)]
    pub comment: String,
    /// Set on a parameter meant to be turned: its label, range and step
    /// (see [`crate::knobs`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub knob: Option<crate::Knob>,
}

fn length() -> Quantity {
    Quantity::Length
}

/// Key for a sketch dimension's expression: the constraint's index.
pub fn dim_key(constraint: usize) -> String {
    format!("dim:{constraint}")
}

/// A value a parameter can drive: a number, or a whole count.
pub enum Field<'a> {
    Number(&'a mut f64),
    Count(&'a mut u32),
}

impl Field<'_> {
    pub fn get(&self) -> f64 {
        match self {
            Field::Number(v) => **v,
            Field::Count(n) => **n as f64,
        }
    }

    /// Set the value. A count takes the nearest whole number, which must
    /// not be negative.
    pub fn set(&mut self, value: f64) -> Result<(), String> {
        match self {
            Field::Number(v) => **v = value,
            Field::Count(n) => {
                let whole = value.round();
                if !(0.0..=u32::MAX as f64).contains(&whole) {
                    return Err(format!("a count can't be {value}"));
                }
                **n = whole as u32;
            }
        }
        Ok(())
    }
}

/// A drivable value: (key, label, quantity, field).
pub type Value<'a> = (&'static str, &'static str, Quantity, Field<'a>);

/// A value as dialogs list it: what it is now and the expression it follows.
#[derive(Clone, Debug, PartialEq)]
pub struct Driven {
    pub key: String,
    pub label: String,
    pub quantity: Quantity,
    pub value: f64,
    pub expr: Option<String>,
}

fn number<'a>(key: &'static str, label: &'static str, quantity: Quantity, field: &'a mut f64) -> Value<'a> {
    (key, label, quantity, Field::Number(field))
}

/// The values of a profile drawn in a feature (not picked from a sketch).
fn profile_values<'a>(sketch: &'a mut crate::Sketch, out: &mut Vec<Value<'a>>) {
    use Quantity::Length;
    match sketch {
        crate::Sketch::Rect { offset, center, size, .. } => {
            let ([x, y], [w, h]) = (center, size);
            out.extend([
                number("profile_width", "Profile width", Length, w),
                number("profile_height", "Profile height", Length, h),
                number("profile_x", "Profile center X", Length, x),
                number("profile_y", "Profile center Y", Length, y),
                number("profile_offset", "Profile plane offset", Length, offset),
            ]);
        }
        crate::Sketch::Circle { offset, center, radius, .. } => {
            let [x, y] = center;
            out.extend([
                number("profile_radius", "Profile radius", Length, radius),
                number("profile_x", "Profile center X", Length, x),
                number("profile_y", "Profile center Y", Length, y),
                number("profile_offset", "Profile plane offset", Length, offset),
            ]);
        }
        crate::Sketch::Profiles { .. } => {}
    }
}

/// Where a primitive sits on its plane.
fn placement_values<'a>(offset: &'a mut f64, center: &'a mut [f64; 2], out: &mut Vec<Value<'a>>) {
    let [x, y] = center;
    out.extend([
        number("offset", "Plane offset", Quantity::Length, offset),
        number("center_x", "Center X", Quantity::Length, x),
        number("center_y", "Center Y", Quantity::Length, y),
    ]);
}

impl FeatureKind {
    /// Every value a parameter can drive: (key, label, quantity, field).
    pub fn values_mut(&mut self) -> Vec<Value<'_>> {
        use Quantity::{Angle, Count, Length};
        let mut v: Vec<Value<'_>> = Vec::new();
        match self {
            FeatureKind::Sketch { offset, .. } | FeatureKind::Mirror { offset, .. } => v.push(number("offset", "Offset", Length, offset)),
            FeatureKind::Plane { offset, angle, .. } => v.extend([number("offset", "Offset", Length, offset), number("angle", "Angle", Angle, angle)]),
            FeatureKind::Extrude { sketch, distance, .. } => {
                v.push(number("distance", "Distance", Length, distance));
                profile_values(sketch, &mut v);
            }
            FeatureKind::Hole { diameter, depth, kind, .. } => {
                v.extend([number("diameter", "Diameter", Length, diameter), number("depth", "Depth", Length, depth)]);
                match kind {
                    crate::HoleKind::Simple => {}
                    crate::HoleKind::Counterbore { diameter, depth } => {
                        v.push(number("cb_diameter", "Counterbore diameter", Length, diameter));
                        v.push(number("cb_depth", "Counterbore depth", Length, depth));
                    }
                    crate::HoleKind::Countersink { diameter, angle } => {
                        v.push(number("cs_diameter", "Countersink diameter", Length, diameter));
                        v.push(number("cs_angle", "Countersink angle", Angle, angle));
                    }
                }
            }
            FeatureKind::Revolve { sketch, degrees, .. } => {
                v.push(number("degrees", "Angle", Angle, degrees));
                profile_values(sketch, &mut v);
            }
            FeatureKind::Sweep { profile, .. } => profile_values(profile, &mut v),
            FeatureKind::Fillet { radius, .. } => v.push(number("radius", "Radius", Length, radius)),
            FeatureKind::Chamfer { distance, .. } => v.push(number("distance", "Distance", Length, distance)),
            FeatureKind::Shell { thickness, .. } => v.push(number("thickness", "Thickness", Length, thickness)),
            FeatureKind::Sphere { diameter, offset, center, .. } => {
                v.push(number("diameter", "Diameter", Length, diameter));
                placement_values(offset, center, &mut v);
            }
            FeatureKind::Torus { diameter, section, offset, center, .. } => {
                v.extend([number("diameter", "Ring diameter", Length, diameter), number("section", "Tube diameter", Length, section)]);
                placement_values(offset, center, &mut v);
            }
            FeatureKind::Thread { pitch, .. } => v.push(number("pitch", "Pitch", Length, pitch)),
            FeatureKind::Coil { diameter, end_diameter, pitch, turns, section, offset, center, .. } => {
                v.push(number("diameter", "Diameter", Length, diameter));
                if let Some(end) = end_diameter {
                    v.push(number("end_diameter", "End diameter", Length, end));
                }
                v.extend([
                    number("pitch", "Pitch", Length, pitch),
                    number("turns", "Revolutions", Count, turns),
                    number("section", "Section size", Length, section),
                ]);
                placement_values(offset, center, &mut v);
            }
            FeatureKind::Curve { curve: crate::Curve3::Helix { diameter, end_diameter, pitch, turns, offset, center, .. } } => {
                v.push(number("diameter", "Diameter", Length, diameter));
                if let Some(end) = end_diameter {
                    v.push(number("end_diameter", "End diameter", Length, end));
                }
                v.extend([number("pitch", "Pitch", Length, pitch), number("turns", "Revolutions", Count, turns)]);
                placement_values(offset, center, &mut v);
            }
            FeatureKind::Point { pos } => {
                let [x, y, z] = pos;
                v.extend([number("x", "X", Length, x), number("y", "Y", Length, y), number("z", "Z", Length, z)]);
            }
            FeatureKind::OffsetFace { distance, .. } => v.push(number("distance", "Distance", Length, distance)),
            FeatureKind::Draft { degrees, offset, .. } => {
                v.extend([number("degrees", "Angle", Angle, degrees), number("offset", "Plane offset", Length, offset)])
            }
            FeatureKind::Split { offset, .. } => v.push(number("offset", "Plane offset", Length, offset)),
            FeatureKind::Scale { factor, .. } => v.push(number("factor", "Scale factor", Count, factor)),
            FeatureKind::Blend { radius, .. } => v.push(number("radius", "Radius", Length, radius)),
            FeatureKind::Field { cell, .. } => v.push(number("cell", "Mesh cell (0 = auto)", Length, cell)),
            FeatureKind::Move { translate, degrees, .. } => {
                let [x, y, z] = translate;
                v.extend([
                    number("x", "X distance", Length, x),
                    number("y", "Y distance", Length, y),
                    number("z", "Z distance", Length, z),
                    number("degrees", "Angle", Angle, degrees),
                ]);
            }
            FeatureKind::Canvas { offset, size, rotation, .. } => {
                let [w, h] = size;
                v.extend([
                    number("width", "Width", Length, w),
                    number("height", "Height", Length, h),
                    number("rotation", "Rotation", Angle, rotation),
                    number("offset", "Plane offset", Length, offset),
                ]);
            }
            FeatureKind::Joint { motion, value, min, max, .. } => {
                let q = if *motion == crate::JointMotion::Revolute { Angle } else { Length };
                v.extend([number("value", "Value", q, value), number("min", "Minimum", q, min), number("max", "Maximum", q, max)]);
            }
            FeatureKind::Pattern { pattern: PatternKind::Rectangular { count, spacing, second, .. }, .. } => {
                v.push(("count", "Quantity", Count, Field::Count(count)));
                v.push(number("spacing", "Spacing", Length, spacing));
                if let Some((_, count2, s2)) = second {
                    v.push(("count2", "Second quantity", Count, Field::Count(count2)));
                    v.push(number("spacing2", "Second spacing", Length, s2));
                }
            }
            FeatureKind::Pattern { pattern: PatternKind::Circular { count, degrees, .. }, .. } => {
                v.push(("count", "Quantity", Count, Field::Count(count)));
                v.push(number("degrees", "Total angle", Angle, degrees));
            }
            FeatureKind::Pattern { pattern: PatternKind::Path { count, distance, .. }, .. } => {
                v.push(("count", "Quantity", Count, Field::Count(count)));
                v.push(number("distance", "Distance along path", Length, distance));
            }
            FeatureKind::Part { at, turn, .. } => {
                let ([x, y, z], [rx, ry, rz]) = (at, turn);
                v.extend([
                    number("x", "X", Length, x),
                    number("y", "Y", Length, y),
                    number("z", "Z", Length, z),
                    number("turn_x", "Turn about X", Angle, rx),
                    number("turn_y", "Turn about Y", Angle, ry),
                    number("turn_z", "Turn about Z", Angle, rz),
                ]);
            }
            FeatureKind::ImportMesh { scale, at, turn, .. } => {
                let ([x, y, z], [rx, ry, rz]) = (at, turn);
                v.extend([
                    number("scale", "Scale", Count, scale),
                    number("x", "X", Length, x),
                    number("y", "Y", Length, y),
                    number("z", "Z", Length, z),
                    number("turn_x", "Turn about X", Angle, rx),
                    number("turn_y", "Turn about Y", Angle, ry),
                    number("turn_z", "Turn about Z", Angle, rz),
                ]);
            }
            FeatureKind::Pocket { clearance, .. } => v.push(number("clearance", "Clearance", Length, clearance)),
            FeatureKind::ImportStep { .. }
            | FeatureKind::Axis { .. }
            | FeatureKind::Unsupported { .. }
            | FeatureKind::DeleteFace { .. }
            | FeatureKind::Combine { .. }
            | FeatureKind::Loft { .. }
            | FeatureKind::Curve { curve: crate::Curve3::Spline { .. } } => {}
        }
        v
    }

    /// The value typing goes into while the feature's dialog is open.
    pub fn primary_value(&mut self) -> Option<Value<'_>> {
        let pick = match self {
            FeatureKind::Move { .. } => "x",
            FeatureKind::Plane { angle, .. } if *angle != 0.0 => "angle",
            // A pattern's spacing or angle, as before counts could be typed.
            FeatureKind::Pattern { pattern: PatternKind::Rectangular { .. }, .. } => "spacing",
            FeatureKind::Pattern { pattern: PatternKind::Circular { .. }, .. } => "degrees",
            FeatureKind::Pattern { pattern: PatternKind::Path { .. }, .. } => "distance",
            _ => "",
        };
        let mut values = self.values_mut();
        let at = values.iter().position(|v| pick.is_empty() || v.0 == pick)?;
        Some(values.swap_remove(at))
    }
}

/// What a dimension shows over what it stores: circles are dimensioned by
/// diameter and stored by radius.
fn dimension_scale(sketch: &crate::sketch2d::Sketch, constraint: usize) -> f64 {
    let circle = matches!(sketch.constraints.get(constraint), Some(crate::sketch2d::Constraint::Radius(c, _))
        if matches!(sketch.curves.get(*c), Some(crate::sketch2d::Curve::Circle { .. })));
    if circle { 2.0 } else { 1.0 }
}

impl Document {
    /// Every user parameter's value, in mm or degrees. Parameters may refer
    /// to each other in any order; cycles and unknown names are errors.
    pub fn parameter_values(&self) -> Result<BTreeMap<String, f64>, String> {
        let mut values: BTreeMap<String, f64> = BTreeMap::new();
        let mut pending: Vec<&crate::params::Parameter> = self.parameters.iter().collect();
        while !pending.is_empty() {
            let before = pending.len();
            let mut error = None;
            pending.retain(|p| {
                if !names_in(&p.expression).iter().all(|n| values.contains_key(n)) {
                    return true;
                }
                match evaluate_with(&p.expression, p.quantity, &|n| values.get(n).copied()) {
                    Ok(v) => {
                        values.insert(p.name.clone(), v);
                        false
                    }
                    Err(e) => {
                        error.get_or_insert(format!("{}: {e}", p.name));
                        false
                    }
                }
            });
            if let Some(e) = error {
                return Err(e);
            }
            if pending.len() == before {
                let names: Vec<&str> = pending.iter().map(|p| p.name.as_str()).collect();
                return Err(format!("parameters refer to each other or to unknown names: {}", names.join(", ")));
            }
        }
        Ok(values)
    }

    /// Evaluate a value typed into a box, with the document's parameters.
    pub fn evaluate(&self, text: &str, quantity: Quantity) -> Result<f64, String> {
        let values = self.parameter_values()?;
        evaluate_with(text, quantity, &|n| values.get(n).copied())
    }

    /// The values of feature `index` that a typed expression can set: its
    /// own fields and, for a sketch, its dimensions (a circle's as its
    /// diameter), each with the expression it follows now.
    pub fn driven_values(&mut self, index: usize) -> Vec<Driven> {
        let Some(feature) = self.features.get_mut(index) else { return Vec::new() };
        let exprs = feature.exprs.clone();
        let mut out: Vec<Driven> = feature
            .kind
            .values_mut()
            .into_iter()
            .map(|(key, label, quantity, field)| Driven { key: key.into(), label: label.into(), quantity, value: field.get(), expr: exprs.get(key).cloned() })
            .collect();
        if let FeatureKind::Sketch { sketch, .. } = &feature.kind {
            let mut sketch = sketch.clone();
            for k in 0..sketch.constraints.len() {
                let scale = dimension_scale(&sketch, k);
                let name = sketch.constraints[k].label();
                let Some(v) = sketch.constraints[k].value_mut() else { continue };
                let label = if scale == 2.0 { "Diameter".to_string() } else { name.to_string() };
                let key = dim_key(k);
                out.push(Driven { label: format!("{label} (dimension {})", k + 1), quantity: Quantity::Length, value: *v * scale, expr: exprs.get(&key).cloned(), key });
            }
        }
        out
    }

    /// Set a value of feature `index` from typed text (see `driven_values`
    /// for the keys). Text naming parameters is kept as the value's
    /// expression, so it follows them; plain numbers unlink it.
    pub fn set_value(&mut self, index: usize, key: &str, text: &str) -> Result<(), String> {
        let values = self.parameter_values()?;
        let lookup = |n: &str| values.get(n).copied();
        let feature = self.features.get_mut(index).ok_or("no such feature")?;
        if let Some(k) = key.strip_prefix("dim:").and_then(|k| k.parse::<usize>().ok()) {
            let FeatureKind::Sketch { sketch, .. } = &mut feature.kind else { return Err("not a sketch".into()) };
            let scale = dimension_scale(sketch, k);
            let v = evaluate_with(text, Quantity::Length, &lookup)?;
            if v <= 0.0 {
                return Err("a dimension must be positive".into());
            }
            let mut solved = sketch.clone();
            *solved.constraints.get_mut(k).and_then(|c| c.value_mut()).ok_or("no such dimension")? = v / scale;
            solved.solve().map_err(|e| e.to_string())?;
            *sketch = solved;
        } else {
            let mut fields = feature.kind.values_mut();
            let (_, _, quantity, field) = fields.iter_mut().find(|f| f.0 == key).ok_or("this feature has no such value")?;
            field.set(evaluate_with(text, *quantity, &lookup)?)?;
        }
        if names_in(text).is_empty() {
            feature.exprs.remove(key);
        } else {
            feature.exprs.insert(key.to_string(), text.trim().to_string());
        }
        Ok(())
    }

    /// Re-evaluate every stored expression into its field (and re-solve
    /// sketches whose dimensions changed). Returns problems to report.
    pub fn apply_expressions(&mut self) -> Vec<String> {
        let values = match self.parameter_values() {
            Ok(v) => v,
            Err(e) => return vec![e],
        };
        let lookup = |n: &str| values.get(n).copied();
        let mut errors = Vec::new();
        for feature in &mut self.features {
            if feature.exprs.is_empty() {
                continue;
            }
            let exprs = feature.exprs.clone();
            let mut sketch_changed = false;
            for (key, text) in &exprs {
                if let Some(k) = key.strip_prefix("dim:").and_then(|k| k.parse::<usize>().ok()) {
                    let FeatureKind::Sketch { sketch, .. } = &mut feature.kind else { continue };
                    let scale = dimension_scale(sketch, k);
                    let Some(v) = sketch.constraints.get_mut(k).and_then(|c| c.value_mut()) else { continue };
                    match evaluate_with(text, Quantity::Length, &lookup).map(|x| x / scale) {
                        Ok(new) if (*v - new).abs() > 1e-12 => {
                            *v = new;
                            sketch_changed = true;
                        }
                        Ok(_) => {}
                        Err(e) => errors.push(format!("{} dimension: {e}", feature.name)),
                    }
                    continue;
                }
                let mut fields = feature.kind.values_mut();
                if let Some((_, label, quantity, field)) = fields.iter_mut().find(|f| f.0 == key) {
                    if let Err(e) = evaluate_with(text, *quantity, &lookup).and_then(|v| field.set(v)) {
                        errors.push(format!("{} {}: {e}", feature.name, label.to_lowercase()));
                    }
                }
            }
            if sketch_changed {
                if let FeatureKind::Sketch { sketch, .. } = &mut feature.kind {
                    if let Err(e) = sketch.solve() {
                        errors.push(format!("{}: {e}", feature.name));
                    }
                }
            }
        }
        errors
    }
}
