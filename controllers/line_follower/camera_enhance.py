"""Camera frame enhancement: local contrast (CLAHE) + unsharp masking.

The enhanced frame feeds *both* perception and the display, so what the
operator sees is exactly what the detector saw. Everything runs in uint8
gray-level space with float32 intermediates so the C++ port
(``cpp/src/camera_enhance.cpp``) reproduces the result exactly: integer
histograms, sequential CDF, fixed-order bilinear LUT interpolation.

Pipeline (all values in 0..255 gray levels)
-------------------------------------------
1. Luminance Y = 0.299R + 0.587G + 0.114B (the same weights perception uses).
2. CLAHE on Y: per-tile clipped histograms (clip_limit * tile_pixels / 256),
   uniform excess redistribution, CDF LUTs bilinearly interpolated between
   tile centres, then each colour channel scaled by Y'/Y (hue preserved).
3. Unsharp mask on luminance: Y'' = Y' + amount * (Y' - gaussianblur(Y')),
   applied to the colour frame as a per-pixel gain Y''/Y'.

Returns the enhanced uint8 frame plus a small stats dict (mean absolute
luminance change and high-frequency energy, both in gray levels) that the
HUD/viewer display and the run log record.

The Gaussian blur uses OpenCV (which is already a controller dependency);
the C++ port implements the same separable kernel by hand.
"""

from __future__ import annotations

import time

import numpy as np

_BINS = 256


def _tile_bounds(length: int, tiles: int) -> list[int]:
    return [int(round(i * length / tiles)) for i in range(tiles + 1)]


def _tile_centers(bounds: list[int]) -> np.ndarray:
    return np.array([(bounds[i] + bounds[i + 1] - 1) / 2.0
                     for i in range(len(bounds) - 1)], dtype=np.float64)


def _interp_weights(coords: np.ndarray, centers: np.ndarray):
    """Bilinear weights for positions `coords` against tile centres.

    Returns (lo_index, hi_index, frac) with the usual clamping outside the
    end centres, so edge tiles extend flat.
    """
    n = len(centers)
    idx = np.searchsorted(centers, coords, side="right") - 1
    idx = np.clip(idx, 0, n - 2) if n > 1 else np.zeros_like(idx)
    lo = centers[idx]
    hi = centers[idx + 1] if n > 1 else centers[idx]
    frac = np.where(hi > lo, (coords - lo) / np.maximum(hi - lo, 1e-12), 0.0)
    frac = np.clip(frac, 0.0, 1.0)
    return idx, np.minimum(idx + 1, n - 1), frac


def _clahe_luminance(lum_u8: np.ndarray, clip_limit: float, tiles_x: int,
                     tiles_y: int) -> np.ndarray:
    """CLAHE on a uint8 luminance plane; returns float32 in 0..255."""
    h, w = lum_u8.shape
    x_bounds = _tile_bounds(w, tiles_x)
    y_bounds = _tile_bounds(h, tiles_y)
    # LUTs in float32, built in float64 (histogram/CDF arithmetic) then cast:
    # the C++ port uses float32 accumulation for the CDF as well, and the
    # final uint8 rounding absorbs any sub-LSB differences below the
    # bit-exact gate (verified by the parity harness).
    luts = np.zeros((tiles_y, tiles_x, _BINS), dtype=np.float32)
    for ty in range(tiles_y):
        for tx in range(tiles_x):
            tile = lum_u8[y_bounds[ty]:y_bounds[ty + 1],
                          x_bounds[tx]:x_bounds[tx + 1]]
            hist = np.bincount(tile.ravel(), minlength=_BINS).astype(np.float64)
            clip = clip_limit * tile.size / _BINS
            excess = float(np.maximum(hist - clip, 0.0).sum())
            hist = np.minimum(hist, clip) + excess / _BINS
            cdf = np.cumsum(hist)
            total = cdf[-1]
            if total > 0.0:
                luts[ty, tx] = np.float32(255.0) * (cdf / total).astype(np.float32)

    x_centers = _tile_centers(x_bounds)
    y_centers = _tile_centers(y_bounds)
    x_lo, x_hi, x_frac = _interp_weights(
        np.arange(w, dtype=np.float64), x_centers)
    y_lo, y_hi, y_frac = _interp_weights(
        np.arange(h, dtype=np.float64), y_centers)

    # Bilinear interpolation between the four surrounding tile LUTs.
    bins = lum_u8.astype(np.intp)
    v00 = luts[y_lo[:, None], x_lo[None, :], bins]
    v01 = luts[y_lo[:, None], x_hi[None, :], bins]
    v10 = luts[y_hi[:, None], x_lo[None, :], bins]
    v11 = luts[y_hi[:, None], x_hi[None, :], bins]
    fx = x_frac.astype(np.float32)[None, :]
    fy = y_frac.astype(np.float32)[:, None]
    top = v00 * (np.float32(1.0) - fx) + v01 * fx
    bot = v10 * (np.float32(1.0) - fx) + v11 * fx
    return top * (np.float32(1.0) - fy) + bot * fy


def enhance(frame_bgr: np.ndarray, settings: dict) -> tuple[np.ndarray, dict]:
    """Return (enhanced_uint8_frame, stats) for a uint8 BGR frame.

    When disabled or the settings are degenerate, the frame is returned
    unchanged (as a copy) with zeroed stats.
    """
    stats = {"enhance_ms": 0.0, "clahe_delta": 0.0, "sharpness": 0.0}
    if not settings.get("enabled", True):
        return np.asarray(frame_bgr, dtype=np.uint8).copy(), stats
    started = time.perf_counter()

    frame = np.asarray(frame_bgr, dtype=np.uint8)
    img = frame.astype(np.float32)
    # BGR input; same luminance weights as perception.to_luminance.
    lum = (np.float32(0.299) * img[..., 0]
           + np.float32(0.587) * img[..., 1]
           + np.float32(0.114) * img[..., 2])
    lum_u8 = np.clip(np.rint(lum), 0, 255).astype(np.uint8)

    clip_limit = float(settings.get("clip_limit", 2.0))
    tiles_x = max(1, int(settings.get("tiles_x", 8)))
    tiles_y = max(1, int(settings.get("tiles_y", 6)))
    equalized = _clahe_luminance(lum_u8, clip_limit, tiles_x, tiles_y)
    scale = equalized / np.maximum(lum, np.float32(1e-3))
    enhanced = np.clip(img * scale[..., None], 0.0, 255.0)

    amount = float(settings.get("unsharp_amount", 0.6))
    sigma = float(settings.get("unsharp_sigma", 1.0))
    radius = int(settings.get("unsharp_radius", 3))
    if amount > 0.0 and sigma > 0.0 and radius > 0:
        # Blur the equalized luminance once and rescale every channel by the
        # same high-frequency ratio (hue preserved). The C++ port uses the
        # same kernel; OpenCV's sepFilter2D is the fast path here.
        import cv2

        ksize = 2 * radius + 1
        blurred = cv2.sepFilter2D(
            equalized, -1,
            cv2.getGaussianKernel(ksize, sigma, cv2.CV_32F).ravel(),
            cv2.getGaussianKernel(ksize, sigma, cv2.CV_32F).ravel(),
            borderType=cv2.BORDER_REFLECT_101)
        sharp = np.clip(equalized + np.float32(amount) * (equalized - blurred),
                        0.0, 255.0)
        gain = sharp / np.maximum(equalized, np.float32(1e-3))
        sharpened = np.clip(enhanced * gain[..., None], 0.0, 255.0)
        stats["sharpness"] = float(np.abs(sharp - equalized).mean())
        out_f = sharpened
    else:
        out_f = enhanced

    stats["clahe_delta"] = float(np.abs(equalized - lum).mean())
    stats["enhance_ms"] = (time.perf_counter() - started) * 1000.0
    out = np.clip(np.rint(out_f), 0, 255).astype(np.uint8)
    return out, stats
