//! Hash maps for grid cells, vertices and edges. Meshing makes millions of
//! look-ups by small integers, where the standard hasher is most of the work.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// A number that looks random, the same for the same `x`.
pub fn mix(x: u64) -> u64 {
    let v = x.wrapping_mul(0x9e37_79b9_7f4a_7c15);
    v ^ (v >> 32)
}

#[derive(Default)]
pub struct IntHasher(u64);

impl IntHasher {
    fn mix(&mut self, x: u64) {
        self.0 = mix(self.0 ^ x);
    }
}

impl Hasher for IntHasher {
    fn write(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(8) {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.mix(u64::from_le_bytes(word));
        }
    }
    fn write_u32(&mut self, x: u32) {
        self.mix(x as u64);
    }
    fn write_u64(&mut self, x: u64) {
        self.mix(x);
    }
    fn write_i64(&mut self, x: i64) {
        self.mix(x as u64);
    }
    fn write_usize(&mut self, x: usize) {
        self.mix(x as u64);
    }
    fn finish(&self) -> u64 {
        self.0
    }
}

pub type IntMap<K, V> = HashMap<K, V, BuildHasherDefault<IntHasher>>;
