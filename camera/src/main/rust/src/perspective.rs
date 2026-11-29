//! Perspective compose geometry: `rebase_to_mean_axis` recenters the camera set
//! so the output camera sits at the middle of the grid, `perspective_window`
//! computes the native-ratio compose window inside the union of the projected
//! frames (capped to the compose pixel budget), and `crop_to_native_ratio` trims
//! the finished stitch to the sensor's native ratio.

use crate::camera::CameraParams;
use crate::imgbuf::Rgba;
use crate::linalg::{Matrix3, Vector3};
use crate::sphere::warped_bounds;
use crate::stitch::COMPOSE_MAX_PIXELS;

/// Rebase every camera with one common rotation so the mean optical axis
/// points down +Z and the mean "right" lies along +X. This is a pure rotation
/// of the whole set (mutual geometry stays intact); the perspective output
/// camera becomes identity at the *center* of the grid, independent of
/// capture order or the estimator's MST root, so distortion is symmetric and
/// the native-ratio window lands around the actual content.
pub(super) fn rebase_to_mean_axis(cams: &mut [CameraParams]) {
    if cams.is_empty() {
        return;
    }
    let mut axis = Vector3::<f64>::zeros();
    let mut right = Vector3::<f64>::zeros();
    for c in cams.iter() {
        axis = axis + c.r.column(2).into_owned();
        right = right + c.r.column(0).into_owned();
    }
    if axis.norm() < 1e-9 || right.norm() < 1e-9 {
        return;
    }
    axis = axis / axis.norm();
    // Mean right, projected into the plane perpendicular to the axis.
    let perp = right - axis * right.dot(&axis);
    if perp.norm() < 1e-9 {
        return;
    }
    let perp = perp / perp.norm();
    // Right-handed frame: perp × up = axis  ⇒  up = axis × perp.
    let up = axis.cross(&perp);
    // R_outᵀ has rows [perp, up, axis]; rebasing is c.r ← R_outᵀ · c.r.
    let r_out_t = Matrix3::from_rows(&[perp.transpose(), up.transpose(), axis.transpose()]);
    for c in cams.iter_mut() {
        c.r = r_out_t * c.r;
    }
}

/// Perspective compose window: union of the projected frames at `scale`,
/// cropped to the largest rectangle of the sensor's native ratio *inside* that
/// union — 4:3, or 3:4 when the union is taller than wide, so a portrait sweep
/// is not trimmed to a landscape band. No black bars: only the union's
/// off-ratio slack is cut. Then shrunk (scale and window together) until the
/// area fits the pixel budget. Returns the inclusive
/// integer window `(u0, v0, u1, v1)` and the committed scale; `u1 - u0 + 1` is
/// the canvas width, matching what the clipped CPU tiles and the GPU mesh both
/// cover.
pub(super) fn perspective_window(
    cams: &[CameraParams],
    full_w: usize,
    full_h: usize,
    mut scale: f64,
) -> Option<(i32, i32, i32, i32, f64)> {
    for _ in 0..4 {
        let (mut bx0, mut by0, mut bx1, mut by1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for c in cams.iter() {
            if let Some((u0, v0, u1, v1)) = warped_bounds(full_w, full_h, &c.k(), &c.r, scale, true) {
                bx0 = bx0.min(u0);
                by0 = by0.min(v0);
                bx1 = bx1.max(u1);
                by1 = by1.max(v1);
            }
        }
        // Rejects non-finite bounds *and* the "no camera produced bounds"
        // case (bx0/bx1 still at their MAX/MIN sentinels).
        if !bx0.is_finite() || !by0.is_finite() || !bx1.is_finite() || !by1.is_finite() || !(bx1 > bx0) || !(by1 > by0) {
            return None;
        }
        let bw = bx1 - bx0;
        let bh = by1 - by0;
        // Target ratio in the union's own orientation: a portrait sweep produces a
        // tall union, and forcing a landscape 4:3 on it would cut the top and
        // bottom rows instead of the empty sides.
        let (rw, rh) = if bw >= bh { (4.0, 3.0) } else { (3.0, 4.0) };
        let (cw, ch) = if bw * rh > bh * rw {
            // Union wider than the target: keep the full height, trim the sides.
            (bh * rw / rh, bh)
        } else {
            // Union taller than the target: keep the full width, trim top/bottom.
            (bw, bw * rh / rw)
        };
        let cu = (bx0 + bx1) / 2.0;
        let cv = (by0 + by1) / 2.0;
        let wu0 = (cu - cw / 2.0).floor() as i32;
        let wv0 = (cv - ch / 2.0).floor() as i32;
        let wu1 = (cu + cw / 2.0).ceil() as i32;
        let wv1 = (cv + ch / 2.0).ceil() as i32;
        if wu1 <= wu0 || wv1 <= wv0 {
            return None;
        }
        let area = (wu1 - wu0 + 1) as f64 * (wv1 - wv0 + 1) as f64;
        if area <= COMPOSE_MAX_PIXELS {
            return Some((wu0, wv0, wu1, wv1, scale));
        }
        scale *= (COMPOSE_MAX_PIXELS / area).sqrt();
    }
    None
}

/// Center-crop to the sensor's native ratio (4:3 landscape, 3:4 portrait —
/// whichever the image's own orientation calls for) so a perspective stitch
/// reads like a normal camera photo. The window is already at that ratio, so
/// this only trims rounding/coverage slack — never meaningful content.
pub(super) fn crop_to_native_ratio(img: Rgba) -> Rgba {
    let (w, h) = (img.w as i64, img.h as i64);
    if w < 1 || h < 1 {
        return img;
    }
    let (rw, rh) = if w >= h { (4i64, 3i64) } else { (3, 4) };
    let (tw, th) = if w * rh > h * rw {
        (((h * rw) / rh).max(1), h)
    } else {
        (w, ((w * rh) / rw).max(1))
    };
    if tw >= w && th >= h {
        return img;
    }
    let x0 = ((w - tw) / 2) as usize;
    let y0 = ((h - th) / 2) as usize;
    let mut out = Rgba::new(tw as usize, th as usize);
    for y in 0..th as usize {
        for x in 0..tw as usize {
            out.set(x, y, img.get(x0 + x, y0 + y));
        }
    }
    out
}
