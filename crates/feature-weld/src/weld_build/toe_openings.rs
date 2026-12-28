//! Where the toe of a finished bead has nothing under it: over a notch, a slot or a hole in the face it lies on,
//! or past a corner cut off that face. An opening under a toe that leaves the joint itself whole does not change
//! the weld: the bead runs on at its size and the user is told where, once a weld (AlexanderMech, 24 Dec).
//!
//! Read from the beads themselves, whichever builder laid them: each edge of a bead that lies on a part's flat or
//! round face is cut where an edge of the part crosses it, so no opening between two places is missed.
//! shortcut: toes on planes and cylinders; upgrade when one on a cone or a freeform face is found to hang over.

use cad_geom::track::Skin;
use solidcraft_kernel::{Body, FaceSurface, face_surface};

use super::arr;

/// The flat or round skin of face `face` of `body`.
pub(super) fn skin(body: &Body, face: usize) -> Option<Skin> {
    match face_surface(body, face)? {
        FaceSurface::Plane { normal, point } => Skin::new(arr(point), arr(normal.vec()), None),
        FaceSurface::Cylinder { origin, axis, radius } => Skin::new(arr(origin), arr(axis.vec()), Some(radius)),
        _ => None,
    }
}

