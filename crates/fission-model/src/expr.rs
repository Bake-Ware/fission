//! Typed values: numbers with units and arithmetic, like Fusion's value
//! boxes (`10+5`, `1 in`, `3*2.5mm`, `(20-4)/2`, `2^3`, `40 * tan(30 deg)`,
//! `pi * d`). Lengths come out in mm, angles in degrees.
//!
//! Functions: `sin cos tan` take an angle (degrees unless `rad` is given),
//! `asin acos atan` give one in degrees, and `sqrt abs floor ceil round min
//! max` work on plain values (`max(a; b)`: values are separated by `;`,
//! since a comma is a decimal point). `pi` is the constant.

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Quantity {
    Length,
    Angle,
    Count,
}

/// Evaluate `text` as a quantity. A bare number takes the default unit (mm
/// or degrees).
pub fn evaluate(text: &str, quantity: Quantity) -> Result<f64, String> {
    evaluate_with(text, quantity, &|_| None)
}

/// Like [`evaluate`], with named values (user parameters, already in mm or
/// degrees) that `lookup` resolves.
pub fn evaluate_with(text: &str, quantity: Quantity, lookup: &dyn Fn(&str) -> Option<f64>) -> Result<f64, String> {
    let mut p = Parser { s: text.trim().as_bytes(), i: 0, quantity, lookup };
    if p.s.is_empty() {
        return Err("enter a value".into());
    }
    let v = p.expr()?;
    p.ws();
    if p.i != p.s.len() {
        return Err(format!("unexpected '{}'", &text.trim()[p.i..]));
    }
    if !v.is_finite() {
        return Err("value isn't a finite number".into());
    }
    Ok(v)
}

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
    quantity: Quantity,
    lookup: &'a dyn Fn(&str) -> Option<f64>,
}

/// The names an expression refers to (not units, which follow numbers).
pub fn names_in(text: &str) -> Vec<String> {
    let b = text.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    let mut after_value = false;
    while i < b.len() {
        let c = b[i];
        if c.is_ascii_digit() || c == b'.' {
            while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'.' || b[i] == b',') {
                i += 1;
            }
            after_value = true;
            continue;
        }
        if c.is_ascii_alphabetic() || c == b'_' {
            let start = i;
            while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_') {
                i += 1;
            }
            // Not functions (a name before a bracket) or constants.
            let mut next = i;
            while next < b.len() && b[next].is_ascii_whitespace() {
                next += 1;
            }
            let call = b.get(next) == Some(&b'(') && function(&text[start..i]).is_some();
            if !after_value && !call && !text[start..i].eq_ignore_ascii_case("pi") {
                out.push(text[start..i].to_string());
            }
            if call {
                after_value = false;
                continue;
            }
            after_value = true;
            continue;
        }
        if !c.is_ascii_whitespace() {
            after_value = c == b')';
        }
        i += 1;
    }
    out
}

impl Parser<'_> {
    fn ws(&mut self) {
        while self.s.get(self.i).is_some_and(|c| c.is_ascii_whitespace()) {
            self.i += 1;
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.ws();
        self.s.get(self.i).copied()
    }

    fn expr(&mut self) -> Result<f64, String> {
        let mut v = self.term()?;
        while let Some(op @ (b'+' | b'-')) = self.peek() {
            self.i += 1;
            let r = self.term()?;
            v = if op == b'+' { v + r } else { v - r };
        }
        Ok(v)
    }

    fn term(&mut self) -> Result<f64, String> {
        let mut v = self.factor()?;
        while let Some(op @ (b'*' | b'/')) = self.peek() {
            self.i += 1;
            let r = self.factor()?;
            if op == b'/' && r == 0.0 {
                return Err("division by zero".into());
            }
            v = if op == b'*' { v * r } else { v / r };
        }
        Ok(v)
    }

    fn factor(&mut self) -> Result<f64, String> {
        match self.peek() {
            Some(b'-') => {
                self.i += 1;
                Ok(-self.factor()?)
            }
            Some(b'+') => {
                self.i += 1;
                self.factor()
            }
            _ => {
                let base = self.primary()?;
                if self.peek() == Some(b'^') {
                    self.i += 1;
                    // Binds tighter than a sign in front, and groups to the right.
                    return Ok(base.powf(self.factor()?));
                }
                Ok(base)
            }
        }
    }

    /// The arguments of a function call, after its opening bracket, each
    /// read as `quantity`.
    fn arguments(&mut self, quantity: Quantity) -> Result<Vec<f64>, String> {
        let outer = std::mem::replace(&mut self.quantity, quantity);
        let mut args = Vec::new();
        loop {
            args.push(self.expr()?);
            match self.peek() {
                Some(b';') => self.i += 1,
                Some(b')') => {
                    self.i += 1;
                    break;
                }
                _ => {
                    self.quantity = outer;
                    return Err("missing ')'".into());
                }
            }
        }
        self.quantity = outer;
        Ok(args)
    }

    fn primary(&mut self) -> Result<f64, String> {
        match self.peek() {
            Some(b'(') => {
                self.i += 1;
                let v = self.expr()?;
                if self.peek() != Some(b')') {
                    return Err("missing ')'".into());
                }
                self.i += 1;
                Ok(v * self.unit()?)
            }
            Some(c) if c.is_ascii_digit() || c == b'.' || c == b',' => {
                let start = self.i;
                while self.s.get(self.i).is_some_and(|c| c.is_ascii_digit() || *c == b'.' || *c == b',') {
                    self.i += 1;
                }
                // Accept a decimal comma too.
                let text = std::str::from_utf8(&self.s[start..self.i]).unwrap().replace(',', ".");
                let n: f64 = text.parse().map_err(|_| format!("'{text}' isn't a number"))?;
                Ok(n * self.unit()?)
            }
            // A parameter name (units only follow numbers).
            Some(c) if c.is_ascii_alphabetic() || c == b'_' => {
                let start = self.i;
                while self.s.get(self.i).is_some_and(|c| c.is_ascii_alphanumeric() || *c == b'_') {
                    self.i += 1;
                }
                let name = std::str::from_utf8(&self.s[start..self.i]).unwrap();
                if let (Some(f), Some(b'(')) = (function(name), self.peek()) {
                    self.i += 1;
                    let args = self.arguments(f.takes.unwrap_or(self.quantity))?;
                    if args.len() < f.min_args || (args.len() > f.min_args && !f.variadic) {
                        return Err(format!("{name}() takes {}{} value{}", if f.variadic { "at least " } else { "" }, f.min_args, if f.min_args == 1 { "" } else { "s" }));
                    }
                    let v = (f.apply)(&args);
                    return if v.is_finite() { Ok(v) } else { Err(format!("{name}() has no value there")) };
                }
                if name.eq_ignore_ascii_case("pi") {
                    return Ok(std::f64::consts::PI);
                }
                (self.lookup)(name).ok_or_else(|| format!("no parameter named '{name}'"))
            }
            Some(c) => Err(format!("unexpected '{}'", c as char)),
            None => Err("value is incomplete".into()),
        }
    }

    /// Optional unit after a number; returns the factor to mm or degrees.
    fn unit(&mut self) -> Result<f64, String> {
        self.ws();
        let start = self.i;
        while self.s.get(self.i).is_some_and(|c| c.is_ascii_alphabetic() || *c == b'"' || *c == b'\'') {
            self.i += 1;
        }
        let unit = std::str::from_utf8(&self.s[start..self.i]).unwrap().to_ascii_lowercase();
        let length = |f: f64| match self.quantity {
            Quantity::Length => Ok(f),
            _ => Err(format!("'{unit}' is a length unit")),
        };
        match unit.as_str() {
            "" => Ok(1.0),
            "mm" => length(1.0),
            "cm" => length(10.0),
            "m" => length(1000.0),
            "um" => length(0.001),
            "in" | "\"" => length(25.4),
            "ft" | "'" => length(304.8),
            "deg" | "d" if self.quantity == Quantity::Angle => Ok(1.0),
            "rad" if self.quantity == Quantity::Angle => Ok(180.0 / std::f64::consts::PI),
            other => Err(format!("unknown unit '{other}'")),
        }
    }
}

/// A function usable in expressions.
struct Function {
    /// What its arguments are read as (None: whatever the value is).
    takes: Option<Quantity>,
    min_args: usize,
    variadic: bool,
    apply: fn(&[f64]) -> f64,
}

fn function(name: &str) -> Option<Function> {
    let f = |takes, min_args, variadic, apply| Some(Function { takes, min_args, variadic, apply });
    // Angles are in degrees on the way in and out.
    match name.to_ascii_lowercase().as_str() {
        "sin" => f(Some(Quantity::Angle), 1, false, |a| a[0].to_radians().sin()),
        "cos" => f(Some(Quantity::Angle), 1, false, |a| a[0].to_radians().cos()),
        "tan" => f(Some(Quantity::Angle), 1, false, |a| a[0].to_radians().tan()),
        "asin" => f(Some(Quantity::Count), 1, false, |a| a[0].asin().to_degrees()),
        "acos" => f(Some(Quantity::Count), 1, false, |a| a[0].acos().to_degrees()),
        "atan" => f(Some(Quantity::Count), 1, false, |a| a[0].atan().to_degrees()),
        "sqrt" => f(None, 1, false, |a| a[0].sqrt()),
        "abs" => f(None, 1, false, |a| a[0].abs()),
        "floor" => f(None, 1, false, |a| a[0].floor()),
        "ceil" => f(None, 1, false, |a| a[0].ceil()),
        "round" => f(None, 1, false, |a| a[0].round()),
        "min" => f(None, 1, true, |a| a.iter().copied().fold(f64::INFINITY, f64::min)),
        "max" => f(None, 1, true, |a| a.iter().copied().fold(f64::NEG_INFINITY, f64::max)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn len(s: &str) -> f64 {
        evaluate(s, Quantity::Length).unwrap()
    }

    #[test]
    fn numbers_units_and_arithmetic() {
        assert_eq!(len("12"), 12.0);
        assert_eq!(len("12.5 mm"), 12.5);
        assert_eq!(len("1in"), 25.4);
        assert_eq!(len("2 cm + 5"), 25.0);
        assert_eq!(len("3*2.5mm"), 7.5);
        assert_eq!(len("(20-4)/2"), 8.0);
        assert_eq!(len("-5"), -5.0);
        assert_eq!(len("1,5"), 1.5);
        assert_eq!(evaluate("90 deg", Quantity::Angle).unwrap(), 90.0);
        assert!((evaluate("1 rad", Quantity::Angle).unwrap() - 57.29578).abs() < 1e-4);
    }

    #[test]
    fn parameters_by_name() {
        let lookup = |n: &str| match n {
            "width" => Some(40.0),
            "wall" => Some(2.0),
            _ => None,
        };
        assert_eq!(evaluate_with("width", Quantity::Length, &lookup).unwrap(), 40.0);
        assert_eq!(evaluate_with("width/2 - wall", Quantity::Length, &lookup).unwrap(), 18.0);
        assert_eq!(evaluate_with("(width + 1 in)", Quantity::Length, &lookup).unwrap(), 65.4);
        assert!(evaluate_with("depth", Quantity::Length, &lookup).unwrap_err().contains("depth"));
        assert_eq!(names_in("width/2 - wall + 3 mm"), vec!["width", "wall"]);
        assert!(names_in("25 mm").is_empty());
    }

    #[test]
    fn functions_powers_and_pi() {
        let lookup = |n: &str| match n {
            "helix" => Some(40.0),
            "d" => Some(10.0),
            _ => None,
        };
        let count = |s: &str| evaluate_with(s, Quantity::Count, &lookup).unwrap();
        assert!((count("tan(45)") - 1.0).abs() < 1e-12);
        assert!((count("sin(30 deg) + cos(3.14159265358979 rad)") + 0.5).abs() < 1e-12);
        assert!((count("250 * tan(helix) / (pi * 80)") - 0.8346).abs() < 1e-4);
        assert!((evaluate("atan(1)", Quantity::Angle).unwrap() - 45.0).abs() < 1e-12);
        assert_eq!(count("2^3^2"), 512.0);
        assert_eq!(count("-2^2"), -4.0);
        assert_eq!(count("floor(7/2) + ceil(0.2) + round(2.5) + abs(-1)"), 8.0);
        assert_eq!(evaluate_with("max(d; 4 mm; 1 in) - min(d; 4)", Quantity::Length, &lookup).unwrap(), 21.4);
        assert_eq!(evaluate("sqrt(3^2 + 4^2) + 1 mm", Quantity::Length).unwrap(), 6.0);
        // Functions and pi aren't parameter names; a parameter still can be
        // called the same as a function when it isn't followed by a bracket.
        assert_eq!(names_in("d * tan(helix) / pi + max(d; 2)"), vec!["d", "helix", "d"]);
        assert_eq!(names_in("min + 1"), vec!["min"]);
        assert!(evaluate("sqrt(-1)", Quantity::Count).is_err());
        assert!(evaluate("sin(1; 2)", Quantity::Count).is_err());
        assert!(evaluate("max(1; 2", Quantity::Count).is_err());
    }

    #[test]
    fn errors_are_explained() {
        assert!(evaluate("", Quantity::Length).is_err());
        assert!(evaluate("5 parsecs", Quantity::Length).is_err());
        assert!(evaluate("5 in", Quantity::Angle).is_err());
        assert!(evaluate("4/0", Quantity::Length).is_err());
        assert!(evaluate("(3+", Quantity::Length).is_err());
        assert!(evaluate("3 3", Quantity::Length).is_err());
    }
}
