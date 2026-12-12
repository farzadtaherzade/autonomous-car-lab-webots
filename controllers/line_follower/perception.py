"""The part that "sees": perspective warp, a per-frame line model, a curve fit.

Everything here is numpy only (no OpenCV needed), and nothing branches on the
image content: pixels become a probability map, the probability map becomes
weighted centre points, and those become a smooth polynomial. Rows with no
evidence carry ~zero weight instead of being skipped by an ``if``.
"""

from __future__ import annotations

import math

import numpy as np

EPS = 1e-6


class Birdseye:
    """Map the camera image onto a top-down grid in the robot frame.

    The sampling grid is built once from the camera intrinsics and extrinsics,
    so the runtime cost is a bilinear gather. No homography is estimated from
    the image: the geometry is used.

    ``rot``/``mount``/``height`` may be measured from the simulator (the
    controller does exactly that, because a hand-derived SFRotation is easy to
    get backwards). When they are omitted the values in ``params.CAMERA`` are
    used, which is what the offline tests do.
    """

    def __init__(self, camera: dict, grid: dict, rot=None, mount=None,
                 height: float | None = None, focal: float | None = None):
        self.image_w = int(camera["width"])
        self.image_h = int(camera["height"])
        if rot is None:
            # ماتریس پیشفرض همان چارچوب معادل (راست، بالا، عقب) است؛ کالیبراسیون
            # دوربین واقعی Webots را به این چارچوب تبدیل میکند.
            p = math.radians(camera["pitch_deg"])
            c, s = math.cos(p), math.sin(p)
            # columns: camera +X (right), +Y (up), +Z (backward)
            rot = np.array([
                [0.0, s, -c],
                [0.0, c, s],
                [1.0, 0.0, 0.0],
            ])
        self.rot = np.asarray(rot, dtype=np.float64)
        self.mount = np.asarray(
            camera["translation"] if mount is None else mount, dtype=np.float64)
        self.height = float(camera["mount_height_m"] if height is None else height)
        if focal is None:
            focal = (self.image_w / 2.0) / math.tan(
                math.radians(camera["hfov_deg"]) / 2.0)
        self.focal = float(focal)
        self.cx = self.image_w / 2.0
        self.cy = self.image_h / 2.0

        self.res = float(grid["resolution_m"])
        self.rows = int(round((grid["forward_max_m"] - grid["forward_min_m"]) / self.res))
        self.cols = int(round((2.0 * grid["lateral_half_m"]) / self.res))

        d = grid["forward_min_m"] + (np.arange(self.rows) + 0.5) * self.res
        lat = -grid["lateral_half_m"] + (np.arange(self.cols) + 0.5) * self.res
        self.d = d                      # forward distance per row, metres
        self.lat = lat                  # lateral offset per column, metres

        # Ground points in the robot frame: y = -height, and note +z is right.
        pts = np.stack([
            np.repeat(d[:, None], self.cols, axis=1),
            np.full((self.rows, self.cols), -self.height),
            np.repeat(lat[None, :], self.rows, axis=0),
        ], axis=-1)                             # (rows, cols, 3)

        q = (pts - self.mount) @ self.rot       # R^T (P - C)
        z = -q[..., 2]                          # depth in front of the camera
        depth_ok = z > 1e-3
        z = np.where(depth_ok, z, 1.0)
        u = self.cx + self.focal * q[..., 0] / z
        v = self.cy - self.focal * q[..., 1] / z

        inside = ((u >= 0) & (u <= self.image_w - 1) &
                  (v >= 0) & (v <= self.image_h - 1) & depth_ok)
        self.valid = inside
        self.u = np.clip(u, 0.0, self.image_w - 1.0)
        self.v = np.clip(v, 0.0, self.image_h - 1.0)
        self.u0 = np.floor(self.u).astype(np.int32)
        self.v0 = np.floor(self.v).astype(np.int32)
        self.u1 = np.minimum(self.u0 + 1, self.image_w - 1)
        self.v1 = np.minimum(self.v0 + 1, self.image_h - 1)
        self.du = (self.u - self.u0).astype(np.float32)
        self.dv = (self.v - self.v0).astype(np.float32)

    # -- frame in, top-down colour image out --------------------------------
    def warp(self, frame_rgb: np.ndarray) -> np.ndarray:
        """Bilinear gather of ``frame_rgb`` (H, W, 3) onto the grid."""
        f = frame_rgb.astype(np.float32)
        if f.max() > 1.5:          # uint8 pixels
            f /= 255.0
        u0, u1, v0, v1 = self.u0, self.u1, self.v0, self.v1
        du = self.du[..., None]
        dv = self.dv[..., None]
        top = f[v0, u0] * (1.0 - du) + f[v0, u1] * du
        bottom = f[v1, u0] * (1.0 - du) + f[v1, u1] * du
        out = top * (1.0 - dv) + bottom * dv
        return out * self.valid[..., None]

    def row_prior(self, far_weight: float) -> np.ndarray:
        """Continuous trust per row: 1 near the robot, ``far_weight`` at the range."""
        t = np.linspace(0.0, 1.0, self.rows)
        return (1.0 - (1.0 - far_weight) * t).astype(np.float32)


def to_luminance(bev: np.ndarray) -> np.ndarray:
    # وزنهای روشنایی استاندارد؛ ترتیب کانالها تغییری در نتیجه نمیدهد.
    return (0.299 * bev[..., 0] + 0.587 * bev[..., 1] + 0.114 * bev[..., 2]).astype(np.float32)


def line_posterior(lum: np.ndarray, settings: dict,
                   mask: np.ndarray | None = None) -> tuple[np.ndarray, dict]:
    """Soft mixture model of floor / road / line, re-fitted on every frame.

    Returns P(line) per cell plus the fitted parameters. This is the whole
    "recognition" step: no pixel is ever compared against a threshold, each one
    gets a probability of belonging to the darkest component. Three components
    matter: with only two, a uniform road gets split into "dark road" and
    "light road" and the model happily calls the road a line.

    ``mask`` marks the cells the camera can actually see. Cells outside it are
    zero-filled by the warp, and a zero-filled cell is indistinguishable from
    black paint, so they are kept out of the fit and out of the posterior.
    """
    data = lum.astype(np.float64)
    if mask is None:
        mask = np.ones(data.shape, dtype=bool)
    sample = data[mask]
    k = int(settings["components"])
    if sample.size < 16:
        return (np.zeros_like(data, dtype=np.float32),
                {"mu_dark": 0.0, "mu_light": 0.0, "mu_middle": 0.0,
                 "sigma_dark": 0.0, "contrast": 0.0, "weights": [],
                 "line_fraction": 0.0, "sample_cells": int(sample.size)})

    percentiles = settings["init_percentiles"][:k]
    mu = np.array([np.percentile(sample, q) for q in percentiles], dtype=np.float64)
    var = np.full(k, max(float(sample.var()), settings["min_sigma"] ** 2), dtype=np.float64)
    weight = np.full(k, 1.0 / k, dtype=np.float64)

    for _ in range(int(settings["em_iterations"])):
        logp = np.empty((k, sample.size), dtype=np.float64)
        for j in range(k):
            logp[j] = (math.log(weight[j] + EPS)
                       - 0.5 * math.log(2.0 * math.pi * var[j])
                       - (sample - mu[j]) ** 2 / (2.0 * var[j]))
        expo = np.exp(logp - logp.max(axis=0))
        resp = expo / (expo.sum(axis=0) + EPS)
        for j in range(k):
            mass = resp[j].sum() + EPS
            mu[j] = float((resp[j] * sample).sum() / mass)
            var[j] = max(float((resp[j] * (sample - mu[j]) ** 2).sum() / mass),
                         settings["min_sigma"] ** 2)
            weight[j] = float(np.clip(mass / sample.size, EPS, 1.0))

    order = np.argsort(mu)                      # darkest component first
    mu, var, weight = mu[order], var[order], weight[order]

    logp = np.empty((k,) + data.shape, dtype=np.float64)
    for j in range(k):
        logp[j] = (math.log(weight[j] + EPS)
                   - 0.5 * math.log(2.0 * math.pi * var[j])
                   - (data - mu[j]) ** 2 / (2.0 * var[j]))
    expo = np.exp(logp - logp.max(axis=0))
    resp = expo / (expo.sum(axis=0) + EPS)
    dark = (resp[0] * mask).astype(np.float32)
    info = {
        "mu_dark": float(mu[0]),
        "mu_light": float(mu[-1]),
        "mu_middle": float(mu[1]) if k > 1 else float(mu[0]),
        "sigma_dark": float(math.sqrt(var[0])),
        "contrast": float(mu[1] - mu[0]) if k > 1 else 0.0,
        "weights": [round(float(w), 4) for w in weight],
        "line_fraction": float((dark > 0.5).sum() / max(int(mask.sum()), 1)),
        "sample_cells": int(sample.size),
    }
    return dark, info


def centre_points(posterior: np.ndarray, d: np.ndarray, lat: np.ndarray,
                  prior: np.ndarray, stride: int, mass_half: float):
    """Per-row weighted centroid of the posterior, with a continuous trust weight."""
    w = posterior * prior[:, None]
    mass = w.sum(axis=1)
    told = (w * lat[None, :]).sum(axis=1) / (mass + EPS)
    trust = mass / (mass + mass_half)
    keep = slice(None, None, max(1, int(stride)))
    return d[keep], told[keep], trust[keep], mass[keep]


def fit_path(d: np.ndarray, x: np.ndarray, w: np.ndarray, settings: dict) -> dict:
    """Robust weighted quadratic x = a*d^2 + b*d + c, solved by IRLS.

    The quadratic coefficient is the curvature the controller feeds forward;
    ``c`` is the lateral offset of the line at the robot origin.
    """
    # برازش quadratic مقاوم (IRLS): ردیفهایی که شواهد کمی دارند وزن کمتری میگیرند.
    design = np.stack([d * d, d, np.ones_like(d)], axis=1)
    robust = np.ones_like(w)
    beta = np.zeros(3)
    for _ in range(int(settings["irls_iterations"])):
        ww = w * robust
        normal = design.T @ (design * ww[:, None])
        rhs = design.T @ (ww * x)
        try:
            beta = np.linalg.solve(normal + np.eye(3) * 1e-9, rhs)
        except np.linalg.LinAlgError:
            beta = np.linalg.lstsq(design * ww[:, None] ** 0.5, x * ww ** 0.5, rcond=None)[0]
        residual = x - design @ beta
        scale = settings["huber_scale_m"]
        robust = 1.0 / (1.0 + (residual / scale) ** 2)

    ww = w * robust
    residual = x - design @ beta
    denom = ww.sum() + EPS
    rms = float(math.sqrt(float((ww * residual ** 2).sum()) / denom))
    trust_sum = float(w.sum())
    full = max(float(settings.get("coverage_full", 1.0)), EPS)
    coverage = float(np.clip(trust_sum / max(len(w), 1) / full, 0.0, 1.0))
    return {
        "a": float(beta[0]),
        "b": float(beta[1]),
        "c": float(beta[2]),
        "residual_m": rms,
        "coverage": coverage,
        "point_mass": trust_sum,
        "n_points": int(len(w)),
    }


def assess(fit: dict, seg_info: dict, settings: dict) -> float:
    """Turn fit quality + cluster contrast into one confidence number in [0, 1]."""
    coverage = float(np.clip(fit["coverage"], 0.0, 1.0))
    quality = math.exp(-((fit["residual_m"] / settings["residual_tolerance_m"]) ** 2))
    contrast = float(np.clip(seg_info["contrast"] / 0.25, 0.0, 1.0))
    return float(np.clip(coverage * quality * contrast, 0.0, 1.0))


def perceive(frame_rgb: np.ndarray, bev: Birdseye, prior: np.ndarray,
             seg_settings: dict, fit_settings: dict) -> dict:
    """Full perception pass for one frame."""
    bev_rgb = bev.warp(frame_rgb)
    lum = to_luminance(bev_rgb)
    posterior, seg_info = line_posterior(lum, seg_settings, bev.valid)
    d, x, w, mass = centre_points(posterior, bev.d, bev.lat, prior,
                                  fit_settings["row_stride"], fit_settings["mass_half"])
    fit = fit_path(d, x, w, fit_settings)
    fit["confidence"] = assess(fit, seg_info, fit_settings)
    return {
        "bev_rgb": bev_rgb,
        "posterior": posterior,
        "segmentation": seg_info,
        "points": {"d": d, "x": x, "w": w, "mass": mass},
        "fit": fit,
    }
