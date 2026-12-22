//! The parts library: real modules (boards, screens, switches) saved from
//! STEP files found anywhere, each with where it came from, how far it can
//! be trusted, and its size as measured from the geometry.
//!
//! - [`Library`] is the folder they live in, one folder per part.
//! - [`Manifest`] is what is known about a part, as readable RON.
//! - [`search`] ranks parts, in the library and in the sources.
//! - [`Source`]s are places parts can be listed and fetched from.
//!
//! No kernel and no network here: measuring and HTTP are the caller's (see
//! [`Http`]), so all of it can be tested without either.

pub mod fetch;
mod manifest;
mod place;
pub mod search;
pub mod sources;
mod store;

pub use fetch::{Http, Response};
pub use manifest::{hash, slug, today, Dimension, Hole, Manifest, Measured, Opening, Points, SizeCheck, Stated, Trust, Up, SIZE_TOLERANCE};
pub use place::Placement;
pub use search::Hit;
pub use sources::Source;
pub use store::{with_root, Added, Library, Part};

/// `text` as one word of a shell command.
pub fn quoted(text: &str) -> String {
    let plain = |c: char| c.is_ascii_alphanumeric() || "-_./:@%+=,".contains(c);
    if !text.is_empty() && text.chars().all(plain) {
        text.into()
    } else {
        format!("'{}'", text.replace('\'', "'\\''"))
    }
}

/// The command that fetches a part a design names: by the source it records,
/// checked against the hash of the file the design was made with.
pub fn fetch_command(id: &str, source: &str, sha256: &str) -> String {
    let from = if source.is_empty() { "THE-FILE.step".to_string() } else { quoted(source) };
    let known = sources::is_hit(source);
    let mut out = format!("fission-app parts {} {from} --id {}", if known { "get" } else { "add" }, quoted(id));
    if !sha256.is_empty() {
        out += &format!(" --sha256 {}", quoted(sha256));
    }
    out
}

#[cfg(test)]
mod tests;
