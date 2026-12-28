//! A resistance seam all the way round two round sheets lapped one in the other (#24180 W683: a duct's sleeve,
//! a drum's end, a muffler), from one click on the lap or on its round edge. [`super::lap::rim`] knows a flat
//! lid's rim and [`super::seam_path`] a straight edge of the sheet; a whole tube has neither. The path is the
//! circle through the click about the tubes' axis, and each zone of the marks is a plain ring on the outer
//! faces, as wide and as high as on flat sheets ([`crate::weld_spot::MARKS`]).
//! shortcut: whole tubes about one axis, resistance only, the marks alone (no nugget on curved sheets, as
//! along a straight seam there); upgrade when a beam or arc seam round a tube is asked for.

use std::f64::consts::TAU;

use cad_geom::about_line::{lean, off_line, same_line};
use solidcraft_kernel::api::Vec3;
use solidcraft_kernel::profiles::zone_tolerance;
use solidcraft_kernel::{Body, EdgeCurveKind, FaceSurface, PathSeg, face_surface};

use super::{
    BuiltWeld, Heat, Picked, Result, WeldBuildRefusal, arr, fit_up, heat, lengths, named, picked, seam_shows, size, spot_stack, vadd, vscale, vsub,
    vunit,
};
use crate::weld::WeldSettings;
use crate::weld_rolled::turned;
use crate::weld_seam::{SeamRefusal, SeamShows};
use crate::weld_spot::{MARKS, MarkTop, SpotNotice};

type P3 = [f64; 3];

/// How far before the face clicked the line into the sheets starts (mm).
const BEFORE: f64 = 0.01;

/// One tube of the lap: its two walls where the line in from the click meets them.
struct Sheet {
    part: usize,
    faces: [usize; 2],
    radii: [f64; 2],
    /// How far along that line each wall is, and how far each reaches along the axis.
    at: [f64; 2],
    reach: [[f64; 2]; 2],
}

/// A seam round tubes lapped one in the other.
struct RoundSeam {
    /// The face clicked, and where the seam starts on it.
    lead: Picked,
    start: P3,
    /// The seam's own centre, how far along the axis from its origin that is, and the axis.
    centre: P3,
    level: f64,
    axis: P3,
    /// Whether the face clicked looks away from the axis.
    outward: bool,
    /// The tubes, the one clicked first.
    sheets: Vec<Sheet>,
}

/// The radius of face `face` of `body` and how far it reaches along the axis `about`, where it is a whole
/// tube's wall about it: a cylinder between two whole circles. `None` for any other face.
fn whole_wall(body: &Body, face: usize, about: (Vec3, Vec3), zone: f64) -> Option<(f64, [f64; 2])> {
    let on_axis = |p: Vec3, a: Vec3| same_line((p, a), about, 1e-6, zone);
    let Some(FaceSurface::Cylinder { origin, axis, radius }) = face_surface(body, face) else { return None };
    if !on_axis(origin, axis.vec()) {
        return None;
    }
    // (each level with the turn its arcs make)
    let mut rims: Vec<(f64, f64)> = Vec::new();
    for e in body.rim_edges(&[face]).ok()? {
        let EdgeCurveKind::Circle { center, axis, span, .. } = body.edge_curve_kind(e) else { return None };
        if !on_axis(center, axis.vec()) {
            return None;
        }
        let level = lean(Vec3::from(vsub(arr(center), arr(about.0))), about.1);
        match rims.iter_mut().find(|(l, _)| (*l - level).abs() <= zone) {
            Some((_, turn)) => *turn += span.abs(),
            None => rims.push((level, span.abs())),
        }
    }
    let [(a, one), (b, other)] = rims[..] else { return None };
    (one >= TAU - 1e-6 && other >= TAU - 1e-6).then_some((radius, [a.min(b), a.max(b)]))
}

/// The seam `s` names round tubes lapped one in the other. `None` for any other seam.
fn read(s: &WeldSettings, parts: &[(&str, &Body)]) -> Option<RoundSeam> {
    if !matches!(heat(s), Ok(Heat::Resistance)) {
        return None;
    }
    let line = picked(s, "line", parts).ok()?;
    let lead = *line.first()?;
    if line.iter().filter(|p| p.part == lead.part).count() != 1 {
        return None;
    }
    let (body, click, w) = (parts.get(lead.part)?.1, lead.at?, size(s, "w").ok()?);
    let zone = zone_tolerance().ok()?;
    let own: Vec<usize> =
        if lead.edge { body.edge_faces_and_points().get(lead.index)?.0.iter().map(|&f| f as usize).collect() } else { vec![lead.index] };
    let (face, about, [low, high]) = own.into_iter().find_map(|f| {
        let Some(FaceSurface::Cylinder { origin, axis, .. }) = face_surface(body, f) else { return None };
        let about = (origin, axis.vec());
        Some((f, about, whole_wall(body, f, about, zone)?.1))
    })?;
    let axis = arr(about.1);
    // through the click, or the seam's width in from the edge clicked, as from a straight one
    let clicked = lean(Vec3::from(vsub(click, arr(about.0))), about.1);
    let level = match lead.edge {
        true if clicked - low < high - clicked => low + w,
        true => high - w,
        false => clicked,
    };
    if !(low..=high).contains(&level) {
        return None;
    }
    let start = vadd(click, vscale(axis, level - clicked));
    let out = arr(body.face_normal_at(face, start.into()).ok().flatten()?);
    let area = picked(s, "area", parts).ok()?;
    let below: Vec<usize> = named(&[&line, &area]).into_iter().filter(|&i| i != lead.part).collect();
    let order = spot_stack(lead.part, face, &below, start, parts).ok()?;
    let tube = |&part: &usize| {
        let sheet = parts.get(part)?.1;
        let mut hits = sheet.face_hits_by_ray(vadd(start, vscale(out, BEFORE)), vscale(out, -1.0)).ok()?;
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        let [near, far, ..] = &hits[..] else { return None };
        let (a, b) = (whole_wall(sheet, near.face, about, zone)?, whole_wall(sheet, far.face, about, zone)?);
        Some(Sheet { part, faces: [near.face, far.face], radii: [a.0, b.0], at: [near.distance, far.distance], reach: [a.1, b.1] })
    };
    let mut sheets: Vec<Sheet> = order.iter().filter_map(tube).collect();
    sheets.sort_by(|a, b| a.at[0].total_cmp(&b.at[0]));
    if below.is_empty() {
        // (found, not picked: one apart past the second is another part, as under a spot)
        let apart = (2..sheets.len()).find(|&k| sheets[k].at[0] - sheets[k - 1].at[1] > zone);
        sheets.truncate(apart.unwrap_or(sheets.len()));
        if sheets.get(1).map(|sheet| &sheet.part) != order.get(1) {
            return None;
        }
    } else if sheets.len() < order.len() {
        return None;
    }
    if sheets.len() < 2 || sheets[0].part != lead.part {
        return None;
    }
    let outward = lean(Vec3::from(out), off_line(Vec3::from(start), about.0, about.1)) > 0.0;
    let centre = vadd(arr(about.0), vscale(axis, level));
    Some(RoundSeam { lead: Picked { index: face, at: Some(start), edge: false, ..lead }, start, centre, level, axis, outward, sheets })
}

/// The place a seam round lapped tubes starts at, and its path; `None` for any other seam.
pub(super) fn ring(s: &WeldSettings, parts: &[(&str, &Body)]) -> Option<(Picked, Vec<PathSeg>)> {
    read(s, parts).map(|seam| (seam.lead, seam.course()))
}

