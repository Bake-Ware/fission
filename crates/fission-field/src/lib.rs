//! Field bodies: solids kept as a signed distance function instead of faces.
//!
//! A B-rep kernel is exact but brittle on free-form shapes. A field never
//! fails a boolean, and blends, offsets and shells are arithmetic on the
//! distance. This crate builds fields from the same sketch [`Profile`]s the
//! B-rep kernel extrudes and revolves, exactly, so a dimension stays the
//! dimension that was typed. The price: no faces or edges to pick, and a
//! mesh (not STEP) on the way out.
//!
//! - [`profile`]: exact distance to a sketch profile in its plane.
//! - [`Field`]: the tree of solids and operations.
//! - [`mesh`]: a field as a triangle mesh, keeping sharp edges sharp.
//! - [`Hybrid`]: any [`Kernel`] plus field bodies, behind the same trait.
//!
//! [`Profile`]: fission_kernel::Profile
//! [`Kernel`]: fission_kernel::Kernel

mod field;
mod fields;
mod hybrid;
pub mod mesh;
pub mod profile;
mod sampled;

pub use field::{Edge, Field};
pub use fields::{FieldSolid, Fields};
pub use hybrid::{Body, Hybrid, Solid};
