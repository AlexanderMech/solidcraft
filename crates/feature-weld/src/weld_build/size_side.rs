//! The side of the standing part a fillet's size up to a pick is measured on
//! ([`size_up_to`](super::size_up_to), W477): the arrow side's corner, or the one behind the standing part.

use cad_geom::det::DetMath;
use solidcraft_kernel::Body;

use solidcraft_geom::PlaneGeom as _;
use solidcraft_kernel::api::{Plane, Vec2};
use solidcraft_kernel::{FaceSurface, face_surface};

use super::{
    FilletPick, MARK_HEIGHT, NO_FAR_CORNER_PICK, Picked, Result, TOUCH, WeldBuildRefusal, arr, dot, edge_break, far_pick, fillet_joints, joint_faces,
    lying_of, picked, run_into, smooth_run, to_segment,
};
use crate::up_to;
use crate::weld::{WeldPick, WeldSettings};
use crate::weld_fillet::{FilletFace, FilletSize};

/// A part and one of its faces.
type Face = (usize, usize);

/// The other side's own weld of a weld on both sides, alone and with its own picks, as it is built: its
/// size up to a pick is measured on it. `None` where the other side has no weld of its own.
fn other_side_alone(s: &WeldSettings) -> Option<WeldSettings> {
    s.sides_apart().map(|(_, other)| other)
}

/// How many times a fillet's throat its equal legs are, in the corner of the first joint its picks name, on
/// the side the weld is on (the arrow side's, for a weld on both): 1 / cos(θ / 2) at the angle θ its faces
/// make, √2 where they are square; at a floating fillet's own angle. `None` for another weld, and where a
/// face is not flat (the angle changes along the joint).
pub fn fillet_leg_per_throat(s: &WeldSettings, parts: &[(&str, &Body)]) -> Option<f64> {
    leg_per_throat(s, parts, s.side == "other" && !s.both_sides)
}

/// [`fillet_leg_per_throat`] on the arrow side and on the other side of a weld on both sides: behind a
/// leaning part the corner is as wide as the one in front is narrow (W479). A weld of its own there is read
/// at its own joint. A weld on one side gives that side's twice.
pub fn fillet_legs_per_throat(s: &WeldSettings, parts: &[(&str, &Body)]) -> [Option<f64>; 2] {
    if !s.both_sides {
        return [fillet_leg_per_throat(s, parts); 2];
    }
    let other = match other_side_alone(s) {
        Some(own) => fillet_leg_per_throat(&own, parts),
        None => leg_per_throat(s, parts, true),
    };
    [leg_per_throat(s, parts, false), other]
}

/// The most of [`fillet_leg_per_throat`] on the sides the weld is laid on.
pub(super) fn longest_leg_per_throat(s: &WeldSettings, parts: &[(&str, &Body)]) -> Option<f64> {
    if s.both_sides || s.all_around {
        return [false, true].into_iter().filter_map(|far| leg_per_throat(s, parts, far)).reduce(f64::max);
    }
    fillet_leg_per_throat(s, parts)
}

/// [`fillet_leg_per_throat`] in the corner picked, or with `far` in the one behind the standing part.
fn leg_per_throat(s: &WeldSettings, parts: &[(&str, &Body)], far: bool) -> Option<f64> {
    if s.weld_type != "fillet" {
        return None;
    }
    if s.path.is_some() {
        let half = (s.angle.unwrap_or(90.0).to_radians() / 2.0).det_cos();
        return (half > 1e-6).then(|| 1.0 / half);
    }
    if let Some(sharp) = edge_break::sharp(s, parts, far) {
        return leg_per_throat(&sharp.asked, &sharp.parts(parts), far);
    }
    let line = picked(s, "line", parts).ok()?;
    let near = *fillet_joints(&line, parts).0.first()?;
    let pick = if far { far_pick(&near, parts)? } else { near };
    let (_, on) = joint_faces(&pick, parts)?;
    if on.iter().any(|&(part, f, _)| parts[part].1.planar_face(f).is_none()) {
        return None;
    }
    // the outward normals open by 180° less θ
    let half = ((1.0 - dot(on[0].2, on[1].2)) / 2.0).max(0.0).sqrt();
    (half > 1e-6).then(|| 1.0 / half)
}

/// The place the size goes up to: where it was picked, else (an edge named by its part and index alone) the
/// middle of the edge.
pub(super) fn place(target: &WeldPick, parts: &[(&str, &Body)]) -> Option<[f64; 3]> {
    target.point.or(target.edge).or(target.face).or_else(|| {
        let (_, body) = parts.iter().find(|(name, _)| target.body.as_deref() == Some(*name))?;
        let (_, points) = body.edge_faces_and_points().into_iter().nth(target.index?)?;
        (!points.is_empty()).then(|| run_into::middle_of(&points.into_iter().map(arr).collect::<Vec<_>>()))
    })
}

/// The point of `face` nearest `q`.
fn nearest((part, face): Face, q: [f64; 3], parts: &[(&str, &Body)]) -> Option<[f64; 3]> {
    parts[part].1.closest_to_point(&[face], &[], q).ok().flatten().map(|c| c.to)
}

