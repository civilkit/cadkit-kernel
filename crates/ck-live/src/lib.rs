//! In-between bodies of a drag, by blending built ones (see `docs/live-path.md`).
//!
//! A drag is a path `s -> document`. A few documents along it are built for real ([`Path::add`]); while their structure
//! (faces, edges, names) is the same, every float of the body between them is a smooth function of `s`, so the body and its
//! display mesh are interpolated ([`Path::frame`]) instead of rebuilt. A frame says whether that is proven.

pub mod canon;
pub mod change;
pub mod check;
pub mod conform;
pub mod cross;
pub mod fine;
pub mod group;
pub mod interp;
pub mod mold;
pub mod need;
pub mod path;
pub mod settle;
pub mod skin;
mod roll;
mod skin_io;
pub mod take;
mod twins;
pub mod turn;
pub mod turned;

pub use change::Change;
pub use path::{Frame, Kind, Path, SampleInfo};
pub use take::Take;
