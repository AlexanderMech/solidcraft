//! Tapered and rounded ends of a From/To or an intermittent length on a joint the curved builder lays
//! (round a tube on a tube, a pipe on a ball, a head, an elbow or a cone; B44-U4, B46-14): a cut across
//! the whole bead can only be square, so each such length is sewn on its own, from the same roots with
//! the same legs and face.

use solidcraft_kernel::EdgeCurve;
use solidcraft_kernel::api::Vec3;

use super::{Path, arr};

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

