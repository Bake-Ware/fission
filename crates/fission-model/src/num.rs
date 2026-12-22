//! A number in the scene: typed plainly, or as an expression over the
//! document's user parameters, by the same rules as every other value box
//! (see [`crate::expr`]).
//!
//! In a design file a number is `32`, `32.0`, or a string: `"wrist / 2 + 4"`.

use std::collections::BTreeMap;
use std::fmt;

use serde::de::{self, Visitor};
use serde::{Deserialize, Deserializer, Serialize, Serializer};

use crate::expr::{evaluate_with, Quantity};

#[derive(Clone, Debug, PartialEq)]
pub enum Num {
    Value(f64),
    Expr(String),
}

/// A point or a direction, each part a number of its own.
pub type Num3 = [Num; 3];

/// The user parameters' values, or why there are none (reported only by a
/// number that needs them).
pub(crate) struct Values(pub Result<BTreeMap<String, f64>, String>);

impl Num {
    pub const ZERO: Num = Num::Value(0.0);

    /// The number's value; an error names it as `what` and quotes it.
    pub(crate) fn get(&self, values: &Values, what: &str, quantity: Quantity) -> Result<f64, String> {
        match self {
            Num::Value(v) if v.is_finite() => Ok(*v),
            Num::Value(v) => Err(format!("{what} can't be {v}")),
            Num::Expr(text) => match &values.0 {
                Ok(map) => evaluate_with(text, quantity, &|n| map.get(n).copied()),
                // Without parameters, arithmetic alone still works.
                Err(why) => evaluate_with(text, quantity, &|_| None).map_err(|_| why.clone()),
            }
            .map_err(|e| format!("{what} \"{text}\": {e}")),
        }
    }

    /// In mm.
    pub(crate) fn length(&self, values: &Values, what: &str) -> Result<f64, String> {
        self.get(values, what, Quantity::Length)
    }
}

/// A point's three lengths; an error says which of `what`'s it is.
pub(crate) fn point(p: &Num3, values: &Values, what: &str) -> Result<[f64; 3], String> {
    let at = |k: usize| p[k].length(values, &format!("{what} {}", ["x", "y", "z"][k]));
    Ok([at(0)?, at(1)?, at(2)?])
}

impl Default for Num {
    fn default() -> Num {
        Num::ZERO
    }
}

impl From<f64> for Num {
    fn from(v: f64) -> Num {
        Num::Value(v)
    }
}

impl From<&str> for Num {
    fn from(text: &str) -> Num {
        Num::Expr(text.into())
    }
}

impl fmt::Display for Num {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Num::Value(v) => write!(f, "{v}"),
            Num::Expr(text) => f.write_str(text),
        }
    }
}

impl Serialize for Num {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        match self {
            Num::Value(v) => s.serialize_f64(*v),
            Num::Expr(text) => s.serialize_str(text),
        }
    }
}

impl<'de> Deserialize<'de> for Num {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Num, D::Error> {
        struct NumVisitor;
        impl Visitor<'_> for NumVisitor {
            type Value = Num;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a number, or an expression in quotes")
            }
            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Num, E> {
                Ok(Num::Value(v))
            }
            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Num, E> {
                Ok(Num::Value(v as f64))
            }
            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Num, E> {
                Ok(Num::Value(v as f64))
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Num, E> {
                Ok(Num::Expr(v.trim().into()))
            }
        }
        d.deserialize_any(NumVisitor)
    }
}
