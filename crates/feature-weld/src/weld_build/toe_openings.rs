//! Where the toe of a finished bead has nothing under it: over a notch, a slot or a hole in the face it lies on,
//! or past a corner cut off that face. An opening under a toe that leaves the joint itself whole does not change
//! the weld: the bead runs on at its size and the user is told where, once a weld (AlexanderMech, 24 Dec).
//!
//! Read from the beads themselves, whichever builder laid them: each edge of a bead that lies on a part's flat or
//! round face is cut where an edge of the part crosses it, so no opening between two places is missed.
//! shortcut: toes on planes and cylinders; upgrade when one on a cone or a freeform face is found to hang over.

use cad_geom::track::Skin;
use solidcraft_kernel::api::Vec3;
use solidcraft_kernel::{Body, FaceSurface, PointClass, face_surface};

use super::{END_FIT, TOUCH, WeldNotice, arr, vadd, vscale, vsub, vunit};

type P3 = [f64; 3];

/// How far in from a toe (mm), in turn, the bead is looked for over the face, and how high over it: a blended toe
/// leaves the face slowly.
const IN: [f64; 4] = [0.1, 0.5, 1.0, 2.0];
const OVER: f64 = 0.01;
/// How the notice starts; the places follow.
pub(super) const RUNS_ON: &str = "The bead runs on at its size where its toe has nothing under it (a notch, a hole or the end of the face). Look at";

/// Whether `n` is the notice [`told`] gives, with the places.
fn by_place(n: &WeldNotice) -> bool {
    matches!(n, WeldNotice::Curved(text) if text.starts_with(RUNS_ON))
}

/// The builder's `notices` as text, each thing told once: that a hole lies under a bead's toe, of its joint and part,
/// only where no notice gives the places.
pub fn in_words(notices: &[WeldNotice]) -> Vec<String> {
    let placed = notices.iter().any(by_place);
    let hole = |n: &WeldNotice| {
        matches!(n, WeldNotice::HoleUnderToe { .. } | WeldNotice::Fillet(crate::weld_fillet::FilletNotice::HoleUnderToe { .. }))
    };
    notices.iter().filter(|n| !(placed && hole(n))).map(ToString::to_string).filter(|text| !text.is_empty()).collect()
}

/// Which of `points` lie in the air: on none of `bodies` and in none.
pub(super) fn in_air(bodies: &[&Body], points: &[P3]) -> Vec<bool> {
    let asked: Vec<Vec3> = points.iter().map(|&p| p.into()).collect();
    let mut air = vec![true; asked.len()];
    for body in bodies {
        if !air.contains(&true) {
            break;
        }
        // (a part holds no place outside its box, which is kept with it: in a design of a thousand bodies asking each
        // of them took more than a second a weld)
        let room = body.exact_bounds().ok().map(|b| b.inflated(2.0 * TOUCH));
        let within = |p: &Vec3| room.is_none_or(|b| b.contains(*p));
        let left: Vec<usize> = air.iter().zip(&asked).enumerate().filter(|(_, (air, p))| **air && within(p)).map(|(k, _)| k).collect();
        let points: Vec<Vec3> = left.iter().filter_map(|&k| asked.get(k)).copied().collect();
        if points.is_empty() {
            continue;
        }
        // (a part that gives no answer is taken to lie there: nothing is told)
        let on = body.points_within_faces(&points, TOUCH).ok().filter(|on| on.len() == points.len());
        let on_it = |at: usize| on.as_ref().is_none_or(|on| on.get(at) != Some(&false));
        let off: Vec<Vec3> = points.iter().enumerate().filter(|(at, _)| !on_it(*at)).map(|(_, p)| *p).collect();
        // (in one call: a call makes the part's search structures again, whatever it asks. One place that cannot be
        // told fails them all: then each by itself)
        let classes = body.classify_points(&off).ok().filter(|classes| classes.len() == off.len());
        let mut classes = classes.into_iter().flatten();
        for (at, (&k, p)) in left.iter().zip(&points).enumerate() {
            let held = on_it(at) || classes.next().or_else(|| body.classify_point(*p).ok()) != Some(PointClass::Outside);
            if let Some(air) = air.get_mut(k) {
                *air = !held;
            }
        }
    }
    air
}

/// The flat or round skin of face `face` of `body`.
pub(super) fn skin(body: &Body, face: usize) -> Option<Skin> {
    match face_surface(body, face)? {
        FaceSurface::Plane { normal, point } => Skin::new(arr(point), arr(normal.vec()), None),
        FaceSurface::Cylinder { origin, axis, radius } => Skin::new(arr(origin), arr(axis.vec()), Some(radius)),
        _ => None,
    }
}

/// Whether the bead goes on through `skin` beside the place `at` on one of its edges, from which it lies `inward`: a seam
/// between two sides of a bead round a corner, in line with the next wall but past its end, is no toe. A root `deep`
/// into the part is not taken for that. `open`: how far in a part is there again; the bead is then looked for half way
/// there, where a corner's crown stands a step over the lower side's: the bead lies on itself there.
/// Where the kernel does not tell on which side of the bead a place just off the skin lies, the skin's own place says it:
/// under a toe the bead ends on the skin, in a seam none of its faces is near.
pub(super) fn runs_through(bead: &Body, skin: &Skin, at: [f64; 2], inward: [f64; 2], open: Option<f64>, deep: f64) -> bool {
    let holds = |far: f64, height: f64| {
        let to = [at[0] + inward[0] * far, at[1] + inward[1] * far];
        bead.contains(vadd(skin.at(to), vscale(skin.off(to), height)).into())
    };
    let through = IN.into_iter().find_map(|far| {
        let side = [1.0_f64, -1.0].into_iter().find(|side| holds(far, side * OVER))?;
        let far = open.map_or(far, |open| 0.5 * open);
        let inside = || {
            let place = skin.at([at[0] + inward[0] * far, at[1] + inward[1] * far]);
            deep == 0.0 && bead.points_within_faces(&[place.into()], 2.0 * OVER).is_ok_and(|on| on == [false])
        };
        Some(holds(far, -side * (deep + 2.0 * OVER)) || inside())
    });
    through == Some(true)
}

/// Whether two skins are one.
pub(super) fn alike(a: &Skin, b: &Skin) -> bool {
    [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]].into_iter().all(|at| a.place(b.at(at))[2].abs() <= END_FIT) && (a.turn() - b.turn()).abs() <= END_FIT
}

/// Which of `points` lie outside `bead`, asked in one call: a call makes the bead's search structures again, whatever it
/// asks. None where it cannot tell one of them.
fn outside(bead: &Body, points: &[P3]) -> Vec<bool> {
    let asked: Vec<Vec3> = points.iter().map(|&p| p.into()).collect();
    match bead.classify_points(&asked) {
        Ok(found) => found.iter().map(|class| matches!(class, PointClass::Outside)).collect(),
        Err(_) => vec![false; points.len()],
    }
}

/// Which way over `skin` the bead lies from the place `at` on one of its edges, which runs `way` there, and how
/// far. `None` where the bead does not lie on the skin beside it.
pub(super) fn laid(bead: &Body, skin: &Skin, at: [f64; 2], way: [f64; 2]) -> Option<([f64; 2], f64)> {
    // (a bead lies inside a round skin where that is a bore)
    let heights: &[f64] = if skin.turn() > 0.0 { &[OVER, -OVER] } else { &[OVER] };
    let to = |inward: [f64; 2], far: f64| [at[0] + inward[0] * far, at[1] + inward[1] * far];
    let mut asked: Vec<([f64; 2], f64, P3)> = Vec::new();
    for inward in [[-way[1], way[0]], [way[1], -way[0]]] {
        for &height in heights {
            asked.extend(IN.map(|far| (inward, far, vadd(skin.at(to(inward, far)), vscale(skin.off(to(inward, far)), height)))));
        }
    }
    // (most edges asked have no bead beside them on the skin: said by the one call; the first place left is asked by itself)
    let out = outside(bead, &asked.iter().map(|&(.., over)| over).collect::<Vec<P3>>());
    let held = asked.iter().zip(out).find(|((.., over), out)| !*out && bead.contains((*over).into()));
    let (&(inward, far, over), _) = held?;
    // on to where the bead ends, straight on from there
    let ahead = vunit(vsub(skin.at(to(inward, far + 0.1)), skin.at(to(inward, far))))?;
    let hits = bead.face_hits_by_ray(over, ahead).ok()?;
    let long = hits.iter().map(|hit| hit.distance).filter(|d| *d > 1e-6).fold(f64::INFINITY, f64::min);
    long.is_finite().then_some((inward, far + long))
}
