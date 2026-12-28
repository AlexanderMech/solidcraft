//! Tapered and rounded ends of a From/To or an intermittent length on a joint the curved builder lays
//! (round a tube on a tube, a pipe on a ball, a head, an elbow or a cone; B44-U4, B46-14): a cut across
//! the whole bead can only be square, so each such length is sewn on its own, from the same roots with
//! the same legs and face.

use solidcraft_kernel::api::Vec3;
use solidcraft_kernel::bead::End;
use solidcraft_kernel::{Body, EdgeCurve};
use solidcraft_weld_curved::{EndShape, Length};

use super::{KERF, Path, TOUCH, arr, far, fillet_in_passes, whole_of};
use crate::weld::WeldSettings;
use crate::weld_build::curved::{Covered, Lengths};
use crate::weld_build::{WeldNotice, WeldTask};

/// The steps a shaped end is read in to find where it is done.
const READ: u32 = 64;
/// A shaped end that reaches less than this (mm) past the end of a root is done there, or starts there: the
/// bead is whole to a millionth of its legs by then, and so short a piece is not sewn.
const HAIR: f64 = 0.2 * KERF;

/// A root read along a course: its parameter, rising, at points along it, each with how far along the
/// course that is (over a closed course's start it counts on).
type Read = Vec<(f64, f64)>;

/// How far along `path` the point `p` is, counted on from `near` round a closed one.
fn place_near(path: &Path, p: Vec3, near: Option<f64>) -> (f64, f64) {
    let (off, s) = path.place(arr(p));
    let s = match near {
        Some(near) if path.closed => {
            let on = (s - near).rem_euclid(path.length());
            near + if on > 0.5 * path.length() { on - path.length() } else { on }
        }
        _ => s,
    };
    (off, s)
}

/// `curve` read along `path`; `None` where it does not lie on it, one way all along.
fn read(path: &Path, curve: &EdgeCurve) -> Option<Read> {
    let [a, b] = curve.interval();
    let mut out: Read = Vec::new();
    for k in 0..=READ {
        let t = a + (b - a) * f64::from(k) / f64::from(READ);
        let (off, s) = place_near(path, curve.point(t)?, out.last().map(|p| p.1));
        if off > TOUCH * TOUCH {
            return None;
        }
        out.push((t, s));
    }
    let way = out.last()?.1 - out.first()?.1;
    out.windows(2).all(|w| (w[1].1 - w[0].1) * way > 0.0).then_some(out)
}

/// The parameter of `curve`, read as `read`, at `s` along `path`; its own end where `s` is within a hair of
/// that or past it.
fn parameter(path: &Path, curve: &EdgeCurve, read: &[(f64, f64)], s: f64) -> Option<f64> {
    let (first, last) = (*read.first()?, *read.last()?);
    let rises = last.1 > first.1;
    let past = |end: (f64, f64), way: f64| (s - end.1) * way >= -1e-6;
    let way = if rises { 1.0 } else { -1.0 };
    if past(first, -way) {
        return Some(first.0);
    }
    if past(last, way) {
        return Some(last.0);
    }
    let w = read.windows(2).find(|w| (s - w[0].1) * way >= 0.0 && (s - w[1].1) * way <= 0.0)?;
    let (mut lo, mut hi) = (w[0].0, w[1].0);
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        let at = place_near(path, curve.point(mid)?, Some(w[0].1)).1;
        if (at - s) * way < 0.0 { lo = mid } else { hi = mid }
    }
    Some(0.5 * (lo + hi))
}

/// A stretch of a root that a length covers: the root, its curve and how it was read, how much further
/// along the course this turn of it is, and where along the course the stretch starts and ends.
struct Stretch<'a> {
    root: usize,
    curve: &'a EdgeCurve,
    read: Read,
    by: f64,
    along: [f64; 2],
}

impl Stretch<'_> {
    fn parameter(&self, path: &Path, s: f64) -> Option<f64> {
        parameter(path, self.curve, &self.read, s - self.by)
    }

}

/// The stretches of the roots `curves` under the length `span` of `path`, in order; `None` where they do not
/// cover all of it, once.
fn stretches<'a>(curves: &'a [Option<EdgeCurve>], path: &Path, [from, to]: [f64; 2]) -> Option<Vec<Stretch<'a>>> {
    let mut out: Vec<Stretch<'a>> = Vec::new();
    for (root, curve) in curves.iter().enumerate() {
        let Some((curve, read)) = curve.as_ref().and_then(|curve| Some((curve, read(path, curve)?))) else { continue };
        let (p, q) = (read.first()?.1, read.last()?.1);
        // (round a closed course a length may run on over its start, and a root lie over it)
        let turns = if path.closed { -2..=2 } else { 0..=0 };
        for by in turns.map(|turn| f64::from(turn) * path.length()) {
            let along = [(p.min(q) + by).max(from), (p.max(q) + by).min(to)];
            // (a scrap too short to sew: the length starts or ends at the next root)
            if along[1] - along[0] > 2.0 * TOUCH {
                out.push(Stretch { root, curve, read: read.clone(), by, along });
            }
        }
    }
    out.sort_by(|a, b| a.along[0].total_cmp(&b.along[0]));
    let (first, last) = (out.first()?.along[0], out.last()?.along[1]);
    let whole = first - from <= 2.0 * TOUCH && to - last <= 2.0 * TOUCH;
    let meet = out.windows(2).all(|w| (w[1].along[0] - w[0].along[1]).abs() <= HAIR);
    (whole && meet).then_some(out)
}

/// What of the roots the length `span` of `path` covers, its start and its end shaped as `ends`.
fn covered(lengths: &Lengths<'_>, curves: &[Option<EdgeCurve>], path: &Path, span: [f64; 2], ends: [End; 2]) -> Option<Vec<Covered>> {
    let run = stretches(curves, path, span)?;
    let (from, to) = (run.first()?.along[0], run.last()?.along[1]);
    let both = ends.iter().all(|end| *end != End::Square);
    let middle = 0.5 * (from + to);
    // each shaped end, and where along the course it is done
    let shape = |last: bool| -> Option<Option<(EndShape, f64)>> {
        let end = ends[usize::from(last)];
        if end == End::Square {
            return Some(None);
        }
        let (on, tip) = if last { (run.last()?, to) } else { (run.first()?, from) };
        let t = on.parameter(path, tip)?;
        let point = on.curve.point(t)?;
        let (long, floor) = lengths.end(on.root, t, end)?;
        let limit = match (both, last) {
            (true, _) => middle,
            (false, true) => from,
            (false, false) => to,
        };
        let off = |s: f64| far(path.at(s), arr(point));
        let (until, reach) = done(off, [tip, limit], long);
        (reach > 2.0 * TOUCH).then_some(Some((EndShape { end, tip: point, until: t, reach, floor }, until)))
    };
    let shapes = [shape(false)?, shape(true)?];
    let mut out = Vec::with_capacity(run.len());
    for on in &run {
        let [start, stop] = on.along;
        let rises = on.rises();
        let mut own = [None; 2];
        for (last, shape) in shapes.iter().enumerate() {
            let Some((shape, until)) = shape else { continue };
            // how far the shape reaches onto this stretch, from the end of it nearer the tip
            let (near, beyond, reaches) = if last == 0 { (start, stop, until - start) } else { (stop, start, stop - until) };
            if reaches <= HAIR {
                continue;
            }
            let until = if (beyond - near).abs() - reaches <= HAIR { beyond } else { *until };
            // (the parameter's lower end is the stretch's start where it rises along the course)
            own[usize::from((last == 0) != rises)] = Some(EndShape { until: on.parameter(path, until)?, ..*shape });
        }
        let [a, b] = [on.parameter(path, start)?, on.parameter(path, stop)?];
        out.push(Covered { root: on.root, rises, length: Length { on: [a.min(b), a.max(b)], shapes: own } });
    }
    Some(out)
}

/// Where a shaped end `long` mm long is done on the way from its tip to `limit` along a course, and how far
/// (`off`) from the tip that is: as far from it as it is long, else the furthest the way gets.
fn done(off: impl Fn(f64) -> f64, [tip, limit]: [f64; 2], long: f64) -> (f64, f64) {
    // (the limit itself last: the two shapes of a short length meet there, with nothing between them)
    let at = |k: u32| if k == READ { limit } else { tip + (limit - tip) * f64::from(k) / f64::from(READ) };
    let mut best = (tip, 0.0);
    for k in 1..=READ {
        let s = at(k);
        let away = off(s);
        if away >= long {
            let (mut lo, mut hi) = (at(k - 1), s);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                if off(mid) >= long { hi = mid } else { lo = mid }
            }
            return (hi, long);
        }
        if away > best.1 {
            best = (s, away);
        }
    }
    best
}
