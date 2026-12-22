//! Finding a part by what people call it.

use serde::Serialize;

use crate::{Library, Trust};

/// Something a search found, in the library or in a source.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Hit {
    /// What to pass on: an id for a part in the library, else what
    /// `parts get` takes (`kicad:...`).
    pub hit: String,
    pub name: String,
    pub maker: String,
    pub category: String,
    /// Where it is: `library`, or the source's name.
    pub place: String,
    pub trust: Trust,
    pub verified: bool,
    pub score: u32,
}

/// Letters and digits only, lower case: "ESP32-S3" and "esp32s3" are one.
pub fn squash(text: &str) -> String {
    text.chars().filter(|c| c.is_alphanumeric()).flat_map(char::to_lowercase).collect()
}

/// The words of a name, split where the letters say so too ("RaspberryPi").
fn words(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let (mut word, mut before) = (String::new(), ' ');
    for c in text.chars() {
        if !c.is_alphanumeric() || (c.is_uppercase() && before.is_lowercase()) {
            out.extend((!word.is_empty()).then(|| std::mem::take(&mut word)));
        }
        if c.is_alphanumeric() {
            word.extend(c.to_lowercase());
        }
        before = c;
    }
    out.extend((!word.is_empty()).then_some(word));
    out
}

/// How well `query` fits something with these names (the first is its own,
/// the rest what people call it) and these other words about it; 0 if a
/// word of the query is nowhere in them.
pub fn score(query: &str, names: &[&str], about: &[&str]) -> u32 {
    let whole = squash(query);
    if whole.is_empty() {
        return 0;
    }
    // The best name for each word counts, so an alias can match one word
    // and the name another.
    let mut total = 0;
    for word in query.split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty()).map(str::to_lowercase) {
        let in_text = |text: &str, exact: u32, prefix: u32, inside: u32| {
            let list = words(text);
            if list.contains(&word) || squash(text) == word {
                exact
            } else if list.iter().any(|w| w.starts_with(&word)) {
                prefix
            } else if squash(text).contains(&word) {
                inside
            } else {
                0
            }
        };
        let best = names.iter().map(|n| in_text(n, 10, 7, 4)).chain(about.iter().map(|a| in_text(a, 3, 2, 1))).max().unwrap_or(0);
        if best == 0 {
            // "esp32 s3" written as one, or the other way round.
            if !names.iter().any(|n| squash(n).contains(&whole)) {
                return 0;
            }
            total += 4;
        }
        total += best;
    }
    // Called exactly that, or nearly; and a short name says more than a
    // long one with the same words in it.
    if names.iter().any(|n| squash(n) == whole) {
        total += 100;
    } else if names.iter().any(|n| squash(n).starts_with(&whole)) {
        total += 20;
    } else if names.iter().any(|n| squash(n).contains(&whole)) {
        total += 10;
    }
    let length = names.first().map_or(0, |n| words(n).len()) as u32;
    total * 10 + 9u32.saturating_sub(length)
}

/// The library's parts that fit `query`, best first.
pub fn library(library: &Library, query: &str) -> Vec<Hit> {
    let mut hits: Vec<Hit> = library
        .list()
        .0
        .into_iter()
        .filter_map(|part| {
            let m = part.manifest;
            let names: Vec<&str> = [m.name.as_str(), m.id.as_str()].into_iter().chain(m.aliases.iter().map(String::as_str)).collect();
            let score = score(query, &names, &[&m.maker, &m.category]);
            (score > 0).then(|| Hit {
                hit: m.id.clone(),
                name: m.title(),
                maker: m.maker.clone(),
                category: m.category.clone(),
                place: "library".into(),
                trust: m.trust,
                verified: m.trust.verified(),
                score,
            })
        })
        .collect();
    rank(&mut hits);
    hits
}

/// Best first; ties by name, so the order never changes between runs.
pub fn rank(hits: &mut [Hit]) {
    hits.sort_by(|a, b| b.score.cmp(&a.score).then_with(|| a.name.cmp(&b.name)).then_with(|| a.hit.cmp(&b.hit)));
}
