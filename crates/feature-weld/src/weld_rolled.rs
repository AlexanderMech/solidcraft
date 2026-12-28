//! Welds on round sheets built from the sheet's own cylinder: the part of a plain ring about its axis, one turn of
//! its section. Cut from the part's own face (its footprint, thickened, then a cut per zone) it took some twenty
//! booleans, half of them on fitted faces.

use solidcraft_kernel::Body;
use solidcraft_kernel::profiles::{self, ProfileCurve as Curve, ProfileRefused};

use crate::weld_seam::{add, scale};

/// The ring between the radii `[inner, outer]` (`inner` 0: solid) about the line through `at` along unit
/// `axis`, over `span` along it from `at`, turned by `angle` from the unit direction `from`, square to it.
pub(crate) fn turned(
    at: [f64; 3],
    axis: [f64; 3],
    from: [f64; 3],
    [inner, outer]: [f64; 2],
    [low, high]: [f64; 2],
    angle: f64,
) -> Result<Body, ProfileRefused> {
    let p = |r: f64, s: f64| add(at, add(scale(from, r), scale(axis, s)));
    let line = |start, end| Curve::Line { start, end };
    let (a, b, c, d) = (p(inner, low), p(outer, low), p(outer, high), p(inner, high));
    profiles::revolve_curves(&[line(a, b), line(b, c), line(c, d), line(d, a)], at, axis, angle, true, None)
}
