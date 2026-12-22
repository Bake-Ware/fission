//! What a body is made of, for pictures of it. Appearance only: a material
//! never changes geometry, and a design without one looks as it always did.
//!
//! ```ron
//! (name: "Lid", kind: Extrude(...), color: Some((0.9, 0.5, 0.1)), material: Some(Printed(layer: 0.2))),
//! ```
//!
//! Bodies have no UVs, so patterns are laid on in the body's own space from
//! three sides (triplanar) and move with it when a joint does.

use serde::{Deserialize, Serialize};

/// A body's material. The feature's `color` tints it; without one, the
/// material's own color shows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Material {
    /// Printed plastic, with its layer lines.
    Printed {
        /// Layer height, in mm. Lines too fine to see are drawn coarser.
        #[serde(default = "default_layer")]
        layer: f64,
        /// The direction it was printed in, in the design's space.
        #[serde(default = "up")]
        up: [f64; 3],
    },
    /// Clear plastic: what's inside shows through.
    Clear {
        /// How much it hides, 0 (glass) to 1.
        #[serde(default = "default_opacity")]
        opacity: f64,
    },
    Metal {
        /// Fine lines from brushing, running along X (along Y on faces square to X).
        #[serde(default)]
        brushed: bool,
    },
    Rubber,
    /// A circuit board: solder mask with traces and pads.
    Circuit,
    /// A picture repeated over the body, from its lowest corner.
    Image {
        /// A PNG or JPEG, relative to the design file.
        path: String,
        /// What one copy of the picture covers, in mm (width, height).
        #[serde(default = "default_size")]
        size: [f64; 2],
    },
}

fn default_layer() -> f64 {
    0.2
}

fn up() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

fn default_opacity() -> f64 {
    0.25
}

fn default_size() -> [f64; 2] {
    [20.0, 20.0]
}

impl Material {
    /// The names [`Material::parse`] takes.
    pub const NAMES: &'static str = "printed[:LAYER], clear[:OPACITY], metal, brushed, rubber, circuit, image:FILE[:WxH]";

    /// A material by name, as on the command line: `printed`, `printed:0.3`,
    /// `clear:0.4`, `image:wood.png:40x20`.
    pub fn parse(text: &str) -> Result<Material, String> {
        let (name, value) = match text.split_once(':') {
            Some((n, v)) => (n, Some(v)),
            None => (text, None),
        };
        let number = |default: f64| match value {
            Some(v) => v.parse::<f64>().ok().filter(|v| v.is_finite() && *v >= 0.0).ok_or(format!("material '{text}': '{v}' isn't a number")),
            None => Ok(default),
        };
        let plain = |m: Material| match value {
            Some(v) => Err(format!("material '{name}' takes no value ('{v}')")),
            None => Ok(m),
        };
        match name.to_ascii_lowercase().as_str() {
            "printed" => Ok(Material::Printed { layer: number(default_layer())?, up: up() }),
            "clear" => Ok(Material::Clear { opacity: number(default_opacity())?.min(1.0) }),
            "metal" => plain(Material::Metal { brushed: false }),
            "brushed" => plain(Material::Metal { brushed: true }),
            "rubber" => plain(Material::Rubber),
            "circuit" => plain(Material::Circuit),
            "image" => {
                let value = value.ok_or("material image needs a file: image:FILE[:WxH]")?;
                let size = |s: &str| -> Option<[f64; 2]> {
                    let (w, h) = s.split_once('x').unwrap_or((s, s));
                    Some([w.parse().ok()?, h.parse().ok()?]).filter(|s: &[f64; 2]| s.iter().all(|v| v.is_finite() && *v > 0.0))
                };
                Ok(match value.rsplit_once(':').and_then(|(p, s)| Some((p, size(s)?))) {
                    Some((path, size)) => Material::Image { path: path.into(), size },
                    None => Material::Image { path: value.into(), size: default_size() },
                })
            }
            _ => Err(format!("unknown material '{name}' (one of: {})", Material::NAMES)),
        }
    }

    /// Its name on the command line, without values.
    pub fn name(&self) -> &'static str {
        match self {
            Material::Printed { .. } => "printed",
            Material::Clear { .. } => "clear",
            Material::Metal { brushed: false } => "metal",
            Material::Metal { brushed: true } => "brushed",
            Material::Rubber => "rubber",
            Material::Circuit => "circuit",
            Material::Image { .. } => "image",
        }
    }

    /// The color it has when the body has none (sRGB 0..1).
    pub fn default_color(&self) -> Option<[f32; 3]> {
        match self {
            Material::Printed { .. } => None,
            Material::Clear { .. } => Some([0.80, 0.90, 0.95]),
            Material::Metal { .. } => Some([0.78, 0.80, 0.82]),
            Material::Rubber => Some([0.16, 0.16, 0.18]),
            Material::Circuit => Some([0.05, 0.36, 0.20]),
            Material::Image { .. } => Some([1.0, 1.0, 1.0]),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Document;

    #[test]
    fn names_parse_with_and_without_values() {
        assert_eq!(Material::parse("printed").unwrap(), Material::Printed { layer: 0.2, up: [0.0, 0.0, 1.0] });
        assert_eq!(Material::parse("Printed:0.3").unwrap(), Material::Printed { layer: 0.3, up: [0.0, 0.0, 1.0] });
        assert_eq!(Material::parse("clear:0.5").unwrap(), Material::Clear { opacity: 0.5 });
        assert_eq!(Material::parse("brushed").unwrap(), Material::Metal { brushed: true });
        assert_eq!(Material::parse("image:a.png:40x20").unwrap(), Material::Image { path: "a.png".into(), size: [40.0, 20.0] });
        assert_eq!(Material::parse("image:a.png").unwrap(), Material::Image { path: "a.png".into(), size: [20.0, 20.0] });
        assert_eq!(Material::parse("image:C:/a.png").unwrap(), Material::Image { path: "C:/a.png".into(), size: [20.0, 20.0] });
        for bad in ["wood", "metal:3", "printed:thick", "image", "clear:-1"] {
            assert!(Material::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn files_without_materials_load_and_save_unchanged() {
        let doc = Document::sample();
        let text = doc.to_ron().unwrap();
        assert!(!text.contains("material"), "nothing new is written: {text}");
        assert_eq!(Document::from_ron(&text).unwrap(), doc);
    }

    #[test]
    fn a_material_is_read_next_to_the_color_and_round_trips() {
        let text = Document::sample().to_ron().unwrap();
        let first = "name: \"Extrude1\",";
        for (ron, want) in [
            ("Printed()", Material::Printed { layer: 0.2, up: [0.0, 0.0, 1.0] }),
            ("Printed(layer: 0.12)", Material::Printed { layer: 0.12, up: [0.0, 0.0, 1.0] }),
            ("Clear()", Material::Clear { opacity: 0.25 }),
            ("Metal(brushed: true)", Material::Metal { brushed: true }),
            ("Rubber", Material::Rubber),
            ("Circuit", Material::Circuit),
            ("Image(path: \"a.png\", size: (5, 6))", Material::Image { path: "a.png".into(), size: [5.0, 6.0] }),
        ] {
            let with = text.replacen(first, &format!("{first} color: Some((1.0, 0.5, 0.0)), material: Some({ron}),"), 1);
            let doc = Document::from_ron(&with).unwrap();
            assert_eq!(doc.features[0].material.as_ref(), Some(&want), "{ron}");
            assert_eq!(Document::from_ron(&doc.to_ron().unwrap()).unwrap(), doc);
            // It changes no geometry.
            assert!(doc.same_except_appearance(&Document::sample()));
        }
    }

    #[test]
    fn the_example_shows_every_material_and_opens() {
        let doc = Document::from_ron(include_str!("../../../docs/examples/pocket-sensor.fission")).unwrap();
        let used: std::collections::BTreeSet<&str> = doc.features.iter().filter_map(|f| f.material.as_ref()).map(Material::name).collect();
        assert_eq!(used.into_iter().collect::<Vec<_>>(), ["brushed", "circuit", "clear", "image", "metal", "printed", "rubber"]);
        let hinge = doc.joint("Hinge").unwrap();
        assert_eq!((hinge.bodies.len(), hinge.min, hinge.max), (4, 0.0, 120.0));
    }
}
