//! A fillet whose toe would pass the plate's own edge: beside a round post, along an edge at a slant over part or all of
//! the weld, past a corner cut off the plate. The leg on the plate is shorter there and follows the edge, the other leg and
//! the rest of the weld keep the size asked, and the user is told (AlexanderMech, 24 Dec: "Same as the post", "like complex
//! welds, always"). So `weld-curved` ends a leg at a sharp edge of its part; it lays these beads, on stand-ins of the
//! two parts that have the plate's own edges and no openings: over a notch, a slot or a hole the bead keeps its size.
//!
//! An own edge is a side of the plate's outline that all of the outline lies to one side of, where the plate does end. A
//! plate equally narrow all along takes the size that fits, as before, and the plate's side where a web runs out over
//! it cuts the bead ([`super::direct::ended_by_sides`]).
//! shortcut: straight joints, whole rings and curved roots; upgrade when a foot with corners, a tapered end, a face on each half or
//! a bar lying on such a plate is asked for.

use cad_geom::track::{self, Skin};
use solidcraft_kernel::api::Vec3;
use solidcraft_kernel::Body;

use super::direct::self;
use super::{TOUCH, arr, toe_openings, vsub};

type P3 = [f64; 3];

/// A plate's own edge: a point of it and the unit way out over it.
struct Side {
    at: P3,
    out: P3,
}

/// The own edges of flat face `face` of `plate`.
fn own_edges(plate: &Body, face: usize) -> Vec<Side> {
    let Some(skin @ Skin::Flat { .. }) = toe_openings::skin(plate, face) else { return Vec::new() };
    let Some(outline) = direct::outline(plate, face, |p| skin.place(p)[0]) else { return Vec::new() };
    let edges = plate.edge_faces_and_points();
    let place = |p: &Vec3| {
        let [u, v, _] = skin.place(arr(*p));
        [u, v]
    };
    let rim: Vec<Vec<[f64; 2]>> =
        outline.into_iter().filter_map(|e| edges.get(e as usize)).map(|(_, points)| points.iter().map(place).collect()).collect();
    let sides = track::own_sides(&rim, 0.1 * TOUCH).into_iter().map(|(at, out)| Side { at: skin.at(at), out: vsub(skin.at(out), skin.at([0.0; 2])) });
    sides.collect()
}

