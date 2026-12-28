//! Joints a pick names beside the inside corners and flush joints
//! ([`joint_weld_type`](super::joint_weld_type)), for the weld type the Weld panel proposes: a flush
//! outside corner, two sheets with uneven ends, and the seams of one folded part. Each names a type
//! whose builder takes the joint.

use solidcraft_kernel::api::Vec3;
use solidcraft_kernel::{Body, EdgeCurveKind};

use super::{
    DEFAULT_REACH_MM, FoundJoint, JointKind, NEIGHBOUR_REACH, Picked, TOUCH, box_beyond, cross, distance_within, dot, seam, standing_face_to_face,
    to_segment, two_largest, vadd, vscale, vsub,
};
use crate::weld_mitre::{flat_side_longer, square_beside, touching_mitre};

mod clicks;
pub(super) use clicks::{groove_edge, plug_rim, round_end};

type P3 = [f64; 3];

/// The outward unit normal of a flat face.
fn normal(body: &Body, face: usize) -> Option<P3> {
    body.face_plane_normal(face).ok().flatten().map(|n| n.value)
}

/// How far flat face `face` reaches along `way`.
fn reach(body: &Body, face: usize, way: P3) -> Option<f64> {
    let [a, b] = body.face_boundary_ends(&[face], way.into()).ok()??;
    Some(dot(vsub(b.into(), a.into()), way).abs())
}

/// Whether flush joint `j` of `joints` between `parts` is an edge weld's rather than a butt weld's:
/// one of the two parts stands on end there. At a flush outside corner (a wall on a plate's edge, a
/// lid let in flush) only one of them does, and which was found first must not matter: a butt weld
/// is refused there (B37-U2, B47-U5).
pub(super) fn edge_joint(parts: [&Body; 2], j: &FoundJoint, joints: &[FoundJoint]) -> bool {
    if flat_mitre(parts, j) {
        return false;
    }
    if standing_face_to_face(parts[j.faces[0].part], j) {
        return true;
    }
    // (two faces flush along more than one side: a tab in a slot, whose gap a butt weld fills)
    let slot = joints.iter().filter(|k| k.kind == JointKind::Flush && k.faces == j.faces).count() > 1;
    !slot && turned(parts, j).is_some_and(|t| standing_face_to_face(parts[t.faces[0].part], &t))
}

/// Whether flush joint `j` between `parts` is the top or the underside of a flat frame's mitred corner: the
/// butt weld it is with the bars cut square (B4-U3). Not the short seam on its outside corner, nor bars
/// mitred on edge, a folded part's flange or a hollow section, whose seams are an edge weld's.
pub(super) fn flat_mitre(parts: [&Body; 2], j: &FoundJoint) -> bool {
    let (part, edge) = j.edge;
    let [body, other] = if part == 0 { parts } else { [parts[1], parts[0]] };
    let Some(top) = j.faces.iter().find(|f| f.part == part).map(|f| f.face) else { return false };
    let Some(cut) = body.topology().edge_face_pair(edge).and_then(|on| on.into_iter().map(|f| f as usize).find(|&f| f != top)) else {
        return false;
    };
    square_beside(body, cut, top) && flat_side_longer(body, cut) && (0..other.face_count()).any(|g| touching_mitre(body, cut, other, g))
}

/// Flush joint `j` read from its other part: along that part's own edge between its flush face and
/// a flat wall. `None` round a bend, and where that part's edge there is rounded.
fn turned(parts: [&Body; 2], j: &FoundJoint) -> Option<FoundJoint> {
    if j.arc.is_some() {
        return None;
    }
    let [first, tip] = j.faces;
    let body = parts[tip.part];
    let off = |points: &[Vec3]| {
        let (Some(s), Some(e)) = (points.first(), points.last()) else { return f64::INFINITY };
        j.path.iter().map(|&q| to_segment(q, [[s.x, s.y, s.z], [e.x, e.y, e.z]])).fold(0.0, f64::max)
    };
    let edges = body.edge_faces_and_points();
    let (edge, _) = edges
        .iter()
        .enumerate()
        .filter(|(_, (faces, _))| faces.contains(&(tip.face as u32)))
        .map(|(e, (_, points))| (e, off(points)))
        .filter(|&(_, d)| d <= DEFAULT_REACH_MM)
        .min_by(|x, y| x.1.total_cmp(&y.1))?;
    let wall = body.topology().edge_face_pair(edge)?.into_iter().map(|f| f as usize).find(|&f| f != tip.face)?;
    body.planar_face(wall)?;
    Some(FoundJoint { faces: [tip, first], edge: (tip.part, edge), ..j.clone() })
}

/// A straight edge between two flat faces: a point on it, its unit direction, its stretch along that
/// from the origin, and its two faces with their normals.
struct Rim {
    on: P3,
    along: P3,
    span: [f64; 2],
    faces: [(usize, P3); 2],
}

fn rim(body: &Body, edge: usize, (faces, points): &(Vec<u32>, Vec<Vec3>)) -> Option<Rim> {
    let [f, g] = faces[..] else { return None };
    if !matches!(body.edge_curve_kind(edge), EdgeCurveKind::Line) {
        return None;
    }
    let (a, b) = (points.first()?, points.last()?);
    let (on, end) = ([a.x, a.y, a.z], [b.x, b.y, b.z]);
    let along = super::vunit(vsub(end, on))?;
    let face = |f: u32| Some((f as usize, normal(body, f as usize)?));
    Some(Rim { on, along, span: [dot(on, along), dot(end, along)], faces: [face(f)?, face(g)?] })
}

/// Whether the edge picked as `p` is the outer edge of a wall's end at a notched outside corner of
/// its part: another wall's outer edge runs beside it, each in front of the other's end, as the
/// notch's fill reads the two (`notch_pair`). The walls' inner edges are the fillet's.
fn open_corner(body: &Body, p: &Picked) -> bool {
    let edges = body.edge_faces_and_points();
    let Some((q, mine)) = p.at.zip(edges.get(p.index).and_then(|e| rim(body, p.index, e))) else { return false };
    let near = |points: &[Vec3]| {
        let ends = points.first().zip(points.last());
        ends.is_some_and(|(s, e)| to_segment(q, [[s.x, s.y, s.z], [e.x, e.y, e.z]]) <= NEIGHBOUR_REACH)
    };
    let others = edges.iter().enumerate().filter(|(e, (_, points))| *e != p.index && near(points));
    others.filter_map(|(e, edge)| rim(body, e, edge)).any(|other| {
        if dot(mine.along, other.along).abs() < 1.0 - 1e-6 {
            return false;
        }
        let ends = [0.0, other.span[1] - other.span[0]].map(|t| dot(vadd(other.on, vscale(other.along, t)), mine.along));
        let long = mine.span[1].min(ends[0].max(ends[1])) - mine.span[0].max(ends[0].min(ends[1]));
        let to = vsub(other.on, mine.on);
        // the point of the other edge level with the click
        let level = vadd(other.on, vscale(other.along, dot(vsub(q, other.on), other.along)));
        let end = |(f, n): (usize, P3), at: P3| reach(body, f, cross(n, mine.along)).is_none_or(|wide| seam::wall_end(body, f, n, wide, at));
        let both = |of: [(usize, P3); 2]| [of, [of[1], of[0]]];
        long > 1e-6
            && both(mine.faces).into_iter().any(|[a, skin_a]| {
                both(other.faces).into_iter().any(|[b, skin_b]| {
                    let (deep_a, deep_b) = (dot(to, a.1), -dot(to, b.1));
                    // (ends within 20° of facing each other are a slit's: cos 20°, as `notch_pair`)
                    dot(a.1, b.1).abs() < 0.939_692_620_785_908_4
                        && deep_a > 1e-6
                        && deep_b > 1e-6
                        && dot(skin_a.1, b.1) > 0.05
                        && dot(skin_b.1, a.1) > 0.05
                        && !(deep_a.max(deep_b) > long && seam::one_metal(&edges, [a.0, b.0], mine.along, long))
                        && end(a, q)
                        && end(b, level)
                })
            })
    })
}

