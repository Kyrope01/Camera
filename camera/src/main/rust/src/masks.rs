//! Compose-resolution seam masks: turn the low-res seam partition into a true
//! partition of the full-res coverage (no unassigned black gaps), and bilinearly
//! upscale the per-frame exposure gain maps to compose resolution.

use crate::sphere::WarpedTile;

/// Build compose-resolution seam masks as a partition of the actual coverage:
/// every pixel covered by any tile is assigned to exactly one covering tile
/// (preferring the tile the low-res seam assigned there), so the masks' union
/// equals the coverage — no unassigned black gaps.
pub(super) fn build_compose_masks(tiles: &[WarpedTile], seam_tiles: &[WarpedTile], low_masks: &[Vec<u8>]) -> Vec<Vec<u8>> {
    let num = tiles.len();
    let mut masks: Vec<Vec<u8>> = tiles.iter().map(|t| vec![0u8; t.img.w * t.img.h]).collect();
    if num == 0 {
        return masks;
    }
    let mut gx0 = i32::MAX;
    let mut gy0 = i32::MAX;
    let mut gx1 = i32::MIN;
    let mut gy1 = i32::MIN;
    for t in tiles {
        gx0 = gx0.min(t.corner_x);
        gy0 = gy0.min(t.corner_y);
        gx1 = gx1.max(t.corner_x + t.img.w as i32);
        gy1 = gy1.max(t.corner_y + t.img.h as i32);
    }
    for gy in gy0..gy1 {
        for gx in gx0..gx1 {
            let mut owner = usize::MAX;
            let mut fallback = usize::MAX;
            for ti in 0..num {
                let t = &tiles[ti];
                let lx = gx - t.corner_x;
                let ly = gy - t.corner_y;
                if lx < 0 || ly < 0 || lx >= t.img.w as i32 || ly >= t.img.h as i32 {
                    continue;
                }
                if t.img.get(lx as usize, ly as usize)[3] == 0 {
                    continue;
                }
                if fallback == usize::MAX {
                    fallback = ti;
                }
                // Does the low-res seam assign this region to tile ti?
                let st = &seam_tiles[ti];
                let slx = (lx as usize * st.img.w / t.img.w.max(1)).min(st.img.w.saturating_sub(1));
                let sly = (ly as usize * st.img.h / t.img.h.max(1)).min(st.img.h.saturating_sub(1));
                if low_masks[ti].get(sly * st.img.w + slx).copied().unwrap_or(0) != 0 {
                    owner = ti;
                    break;
                }
            }
            let chosen = if owner != usize::MAX { owner } else { fallback };
            if chosen != usize::MAX {
                let t = &tiles[chosen];
                let lx = (gx - t.corner_x) as usize;
                let ly = (gy - t.corner_y) as usize;
                masks[chosen][ly * t.img.w + lx] = 1;
            }
        }
    }
    masks
}

/// Bilinear upscale of a per-pixel gain map.
pub(super) fn resize_gain(src: &[f32], sw: usize, sh: usize, dw: usize, dh: usize) -> Vec<f32> {
    if sw == 0 || sh == 0 {
        return vec![1.0f32; dw * dh];
    }
    let mut out = vec![1.0f32; dw * dh];
    for y in 0..dh {
        let fy = ((y as f64 + 0.5) * sh as f64 / dh as f64 - 0.5).clamp(0.0, sh as f64 - 1.0);
        let y0 = fy.floor() as usize;
        let y1 = (y0 + 1).min(sh - 1);
        let ay = (fy - y0 as f64) as f32;
        for x in 0..dw {
            let fx = ((x as f64 + 0.5) * sw as f64 / dw as f64 - 0.5).clamp(0.0, sw as f64 - 1.0);
            let x0 = fx.floor() as usize;
            let x1 = (x0 + 1).min(sw - 1);
            let ax = (fx - x0 as f64) as f32;
            let g00 = src[y0 * sw + x0];
            let g10 = src[y0 * sw + x1];
            let g01 = src[y1 * sw + x0];
            let g11 = src[y1 * sw + x1];
            let top = g00 * (1.0 - ax) + g10 * ax;
            let bot = g01 * (1.0 - ax) + g11 * ax;
            out[y * dw + x] = top * (1.0 - ay) + bot * ay;
        }
    }
    out
}
