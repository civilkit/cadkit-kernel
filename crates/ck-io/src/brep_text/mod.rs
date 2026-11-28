//! OCCT BRep text import (`*.brp`, the shapes FreeCAD stores inside an FCStd document).
//!
//! The format is the public text serialisation of an OCCT shape ("CASCADE Topology V1/V2/V3"): tables of locations,
//! 2D curves, 3D curves and surfaces, then the shape graph. [`parse`] reads the text, [`geom`] turns its curves and
//! surfaces into kernel geometry, and [`build`] walks the graph into a [`ck_topo::body::Body`], one lump per solid.
//!
//! What it keeps from the file: the pcurves of every edge on every face (a seam edge's two), vertex and edge
//! tolerances, face and edge orientations, nested locations, and the order OCCT numbers faces and edges in, so that a
//! document's `Face5` / `Edge12` can be found again ([`FaceSource::index`], [`EdgeSource::index`]).
//!
//! Not read: offset curves, 2D parabolas and hyperbolas, locations with scale or mirror, edges without a 3D curve,
//! triangulations and polygons (they are only a cache of the shape).
pub mod build;
pub mod geom;
pub mod parse;

pub use build::{BrepImport, EdgeSource, FaceSource};

/// Parse `text` and build the shape it holds.
pub fn read_brep(text: &str) -> Result<BrepImport, crate::step::ImportError> {
    let raw = parse::parse(text)?;
    build::build(&raw)
}
