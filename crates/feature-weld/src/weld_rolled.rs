//! Welds on round sheets built from the sheet's own cylinder: a weld's marks, pin or cap there are the
//! part of a plain tube wall in a plain column, one boolean each. Cut from the part's own face (its
//! footprint, thickened, then a cut per zone) they took some twenty, half of them on fitted faces.

use solidcraft_kernel::Body;
use solidcraft_kernel::profiles::{self, ProfileCurve as Curve, ProfileRefused};

use crate::weld_seam::{add, len, scale, sub};
use crate::weld_tack::SQUARE;

/// A round face where a weld's line runs straight out from its axis.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Round {
    /// The axis' point the line passes through, and the axis.
    pub(crate) centre: [f64; 3],
    pub(crate) axis: [f64; 3],
    /// The unit direction from the centre to the wall the weld is on.
    pub(crate) way: [f64; 3],
    pub(crate) radius: f64,
}

impl Round {
    /// Face `face` of `b` as the line through `p` along unit `u` meets it, on the side of its axis `p` is
    /// on. `None` where it is not a cylinder, or the line does not cross its axis square, to `tol`.
    pub(crate) fn at(b: &Body, face: usize, p: [f64; 3], u: [f64; 3], tol: f64) -> Option<Self> {
        let Some(FaceSurface::Cylinder { origin, axis, radius }) = face_surface(b, face) else { return None };
        let (origin, axis): ([f64; 3], [f64; 3]) = (origin.into(), axis.vec().into());
        let centre = add(origin, scale(axis, dot(axis, sub(p, origin))));
        let out = dot(sub(p, centre), u);
        let off = len(sub(sub(p, centre), scale(u, out)));
        (dot(axis, u).abs() <= SQUARE && off <= tol && out.abs() > tol).then(|| Self { centre, axis, way: scale(u, out.signum()), radius })
    }

    /// Whether the unit direction `out` leads away from the axis at the weld.
    pub(crate) fn outward(&self, out: [f64; 3]) -> bool {
        dot(self.way, out) > 0.0
    }

    /// The wall between the radii `[inner, outer]` over the half turn the weld is on, over `span` along
    /// the axis from the centre.
    pub(crate) fn wall(&self, radii: [f64; 2], span: [f64; 2]) -> Result<Body, ProfileRefused> {
        turned(self.centre, self.axis, cross(self.way, self.axis), radii, span, PI)
    }

    /// The skin `h` thick on the face, on the side `out` looks to, as [`Round::wall`].
    pub(crate) fn skin(&self, out: [f64; 3], h: f64, span: [f64; 2]) -> Result<Body, ProfileRefused> {
        let r = self.radius;
        self.wall(if self.outward(out) { [r, r + h] } else { [r - h, r] }, span)
    }

    /// All within the radius, over `span` along the axis from the centre; its seam on the far side.
    pub(crate) fn solid(&self, span: [f64; 2]) -> Result<Body, ProfileRefused> {
        turned(self.centre, self.axis, scale(self.way, -1.0), [0.0, self.radius], span, 2.0 * PI)
    }

    /// [`Round::solid`], and all within `deep` more of the axis over the middle `gap` of it: a bore open between two pipes.
    pub(crate) fn slotted(&self, reach: f64, [gap, deep]: [f64; 2]) -> Result<Body, ProfileRefused> {
        let (r, half, from) = (self.radius, gap / 2.0, scale(self.way, -1.0));
        let corners = [[0.0, -reach], [r, -reach], [r, -half], [r + deep, -half], [r + deep, half], [r, half], [r, reach], [0.0, reach]];
        let corners = corners.map(|[out, along]| Vec3::from(add(self.centre, add(scale(from, out), scale(self.axis, along)))));
        profiles::revolve_curves(&outline(&corners), self.centre, self.axis, 2.0 * PI, true, None)
    }

    /// A unit direction square to the weld's line, askew to the axis: a column's seam there runs along
    /// none of the wall's own directions.
    pub(crate) fn askew(&self) -> [f64; 3] {
        scale(add(self.axis, cross(self.axis, self.way)), FRAC_1_SQRT_2)
    }
}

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
