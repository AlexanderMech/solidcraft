//! Lifting a body onto a face along a direction: the plane through a point square to the
//! direction goes onto the face, and every point of the body keeps its height over that plane,
//! measured along the direction, on the same line. A body drawn standing on a plane (a profile
//! with a height across it, say) so stands on a curved face, each height measured along the one
//! direction. solidcore's deformation ([`solidcore_ops::morph::lift_onto_face`]): surfaces and
//! curves refitted and certified within the tolerance, the volume kept.

use crate::body::Body;
use crate::{KernelError, Result};

/// `target` lifted along `direction` (need not be unit) onto face `face` of `surface` (indices
/// in its face order): the plane through `origin` square to `direction` goes onto the face, and
/// every point keeps its height over that plane, measured along `direction`. The face is used
/// over its parameter box, and each point's line along `direction` must meet it there.
/// Surfaces and curves are refitted within `tolerance` (mm). The result has no history.
pub fn lift_onto_face(target: &Body, surface: &Body, face: usize, origin: [f64; 3], direction: [f64; 3], tolerance: f64) -> Result<Body> {
    if crate::watch::cancelled() {
        return Err(crate::watch::cancelled_error("lift onto a face"));
    }
    target.require_brep("Lift onto a face")?;
    surface.require_brep("Lift onto a face: the face's body")?;
    if face >= surface.face_count() {
        return Err(KernelError::Invalid("lift onto a face: no such face".into()));
    }
    if !origin.iter().chain(&direction).all(|v| v.is_finite()) || direction == [0.0; 3] {
        return Err(KernelError::Invalid("lift onto a face: the origin and direction must be finite, the direction not zero".into()));
    }
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(KernelError::Invalid("lift onto a face: the tolerance must be finite and positive".into()));
    }
    let record = crate::guard("Lift onto a face", || {
        solidcore_ops::morph::lift_onto_face(target.record(), surface.record(), face, origin, direction, tolerance)
            .map_err(|e| KernelError::Failed(format!("Lift onto a face: {e}")))
    })?;
    Body::from_record(record)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profiles::{ProfileCurve, revolve_curves};
    use crate::{box_solid, offset_surface};
    use solidcore_record::Vec3;

    fn rel(a: f64, b: f64) -> f64 {
        (a - b).abs() / b.abs().max(1e-9)
    }

    /// A cylinder-shell sector about Z between radii `ri` and `ro`, `z` from -15 to 15, from
    /// angle -0.5 to 0.5 (radians): its middle along +X.
    fn shell(ri: f64, ro: f64) -> Body {
        let (c, s) = ((-0.5f64).cos(), (-0.5f64).sin());
        let l = |a: [f64; 3], b: [f64; 3]| ProfileCurve::Line { start: a, end: b };
        let p = [
            l([ri * c, ri * s, -15.0], [ro * c, ro * s, -15.0]),
            l([ro * c, ro * s, -15.0], [ro * c, ro * s, 15.0]),
            l([ro * c, ro * s, 15.0], [ri * c, ri * s, 15.0]),
            l([ri * c, ri * s, 15.0], [ri * c, ri * s, -15.0]),
        ];
        revolve_curves(&p, [0.0; 3], [0.0, 0.0, 1.0], 1.0, true, None).unwrap()
    }

    /// The outer face (radius 52) of the shell from 50 to 52, copied out as a sheet of its own.
    fn outer_sheet() -> Body {
        let s = shell(50.0, 52.0);
        let face = s.face_hits_by_ray([60.0, 0.0, 0.0], [-1.0, 0.0, 0.0]).unwrap()[0].face;
        offset_surface(&s, &[face], 0.0, 0.01).unwrap()
    }

    /// A box 2 thick standing on the plane x = 52 (10 by 10, centred on the X axis) lifted along
    /// X onto the cylinder of radius 52: its foot follows the cylinder, x = √(52² − y²), its top
    /// stands 2 over it along X, everywhere; the shear along X keeps its volume, 200.
    #[test]
    fn a_box_on_a_plane_lifted_onto_a_cylinder_keeps_its_heights_along_the_line() {
        let sheet = outer_sheet();
        let target = box_solid(Vec3::new(52.0, -5.0, -5.0), Vec3::new(54.0, 5.0, 5.0)).unwrap();
        let lifted = lift_onto_face(&target, &sheet, 0, [52.0, 0.0, 0.0], [1.0, 0.0, 0.0], 1e-4).unwrap();
        assert!(rel(lifted.volume_at(1e-9).unwrap(), 200.0) < 1e-3, "{}", lifted.volume_at(1e-9).unwrap());
        let foot = |y: f64| (52.0f64 * 52.0 - y * y).sqrt();
        let b = lifted.exact_bounds().unwrap();
        assert!((b.max.x - 54.0).abs() < 1e-3 && (b.min.x - foot(5.0)).abs() < 1e-3, "{b:?}");
        // along the line through (y, z): the top 2 over the cylinder there
        for (y, z) in [(0.0, 0.0), (3.0, 1.0), (-4.5, -4.0)] {
            let hits = lifted.face_hits_by_ray([100.0, y, z], [-1.0, 0.0, 0.0]).unwrap();
            let (top, bottom) = (hits[0].point[0], hits[hits.len() - 1].point[0]);
            assert!((top - foot(y) - 2.0).abs() < 1e-3 && (bottom - foot(y)).abs() < 1e-3, "at ({y}, {z}): {top}, {bottom}");
        }
    }

    /// Lifted onto a plane square to the direction, a body moves by the plane's height over the
    /// origin: a unit cube onto a box's top at z = 5, from the plane z = 0, ends up 5 higher.
    #[test]
    fn onto_a_square_plane_a_body_moves_by_its_height() {
        let base = box_solid(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(10.0, 10.0, 5.0)).unwrap();
        let top = base.face_hits_by_ray([0.0, 0.0, 20.0], [0.0, 0.0, -1.0]).unwrap()[0].face;
        let sheet = offset_surface(&base, &[top], 0.0, 0.01).unwrap();
        let cube = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0)).unwrap();
        let moved = lift_onto_face(&cube, &sheet, 0, [0.0; 3], [0.0, 0.0, 2.0], 1e-4).unwrap();
        let b = moved.exact_bounds().unwrap();
        assert!((b.min.z - 5.0).abs() < 1e-6 && (b.max.z - 6.0).abs() < 1e-6 && (b.max.x - 1.0).abs() < 1e-6, "{b:?}");
        assert!(rel(moved.volume_at(1e-9).unwrap(), 1.0) < 1e-6);
    }

    /// A face index past the faces, a zero or non-finite direction, a non-finite origin and a
    /// tolerance that is not positive are refused; so is a body whose lines along the direction
    /// miss the face.
    #[test]
    fn bad_lifts_are_refused() {
        let sheet = outer_sheet();
        let cube = box_solid(Vec3::new(52.0, -1.0, -1.0), Vec3::new(53.0, 1.0, 1.0)).unwrap();
        let x = [1.0, 0.0, 0.0];
        assert!(lift_onto_face(&cube, &sheet, 9, [52.0, 0.0, 0.0], x, 1e-4).is_err());
        assert!(lift_onto_face(&cube, &sheet, 0, [52.0, 0.0, 0.0], [0.0; 3], 1e-4).is_err());
        assert!(lift_onto_face(&cube, &sheet, 0, [52.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0], 1e-4).is_err());
        assert!(lift_onto_face(&cube, &sheet, 0, [f64::INFINITY, 0.0, 0.0], x, 1e-4).is_err());
        assert!(lift_onto_face(&cube, &sheet, 0, [52.0, 0.0, 0.0], x, 0.0).is_err());
        // past the shell's top (z 15): the lines along X miss the face
        let above = box_solid(Vec3::new(52.0, -1.0, 20.0), Vec3::new(53.0, 1.0, 22.0)).unwrap();
        assert!(lift_onto_face(&above, &sheet, 0, [52.0, 0.0, 0.0], x, 1e-4).is_err());
    }
}
