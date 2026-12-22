"""Shared optical-axis depth in metres for simulated RGB-D cameras."""

import base64
import io

import numpy as np
from PIL import Image

SCALE_M = 0.001
_MAX = np.iinfo(np.uint16).max
# Noise coefficient (1/m), edge band width per side (px), glass dropout probability.
_PROFILES = {
    "mild": (0.002, 1, 0.85),
    "harsh": (0.005, 2, 1.0),
    "sim2real": (0.005, 2, 1.0),
}


def _valid_depth(depth_m, scale_m):
    if not np.isfinite(scale_m) or scale_m <= 0:
        raise ValueError("scale_m must be finite and positive")
    z = np.array(depth_m, dtype=np.float32, copy=True)
    if z.ndim != 2:
        raise ValueError("expected a single-channel depth map")
    z[~((z > 0) & (z <= _MAX * scale_m))] = 0
    return z


def encode_png16(depth_m, *, scale_m=SCALE_M):
    """Quantize to the nearest unit, reserving zero for missing samples."""
    z = _valid_depth(depth_m, scale_m)
    pixels = np.rint(z / scale_m).astype(np.uint16)
    buf = io.BytesIO()
    # Pillow infers I;16 from uint16. Pillow 13 rejects the explicit override.
    Image.fromarray(pixels).save(buf, format="PNG")
    return buf.getvalue()


def decode_png16(png_bytes, *, scale_m=SCALE_M):
    with Image.open(io.BytesIO(png_bytes)) as image:
        if image.format != "PNG" or image.mode not in ("I;16", "I"):
            raise ValueError("expected a single-channel 16-bit PNG")
        return np.asarray(image, dtype=np.float32) * scale_m


def _edges(z, width):
    holes = np.zeros(z.shape, dtype=bool)
    for view, mask in ((z, holes), (z.T, holes.T)):
        jump = np.abs(np.diff(view, axis=0)) > 0.02
        mask[:-1] |= jump
        mask[1:] |= jump
        if width == 2:
            mask[:-2] |= jump[1:]
            mask[2:] |= jump[:-1]
    return holes


def degrade(depth_m, *, profile="nominal", seed=0, step=0, transparent_mask=None):
    """Apply uncalibrated sensor effects without advancing any simulation RNG."""
    z = _valid_depth(depth_m, SCALE_M)
    if profile == "nominal":
        return z
    if profile not in _PROFILES:
        raise ValueError(f"unknown depth profile {profile!r}")
    sigma, width, dropout = _PROFILES[profile]
    rng = np.random.default_rng([step, abs(seed), int(seed < 0)])
    holes = _edges(z, width)
    z += rng.standard_normal(z.shape, dtype=np.float32) * sigma * z**2
    if transparent_mask is not None:
        mask = np.asarray(transparent_mask, dtype=bool)
        if mask.shape != z.shape:
            raise ValueError("transparent mask must match depth dimensions")
        holes |= mask & (rng.random(z.shape) < dropout)
    z[holes | (z < 0) | (z > _MAX * SCALE_M)] = 0
    return z


def payload(camera, depth_m, *, profile="nominal", seed=0, step=0, transparent_mask=None):
    """Return the data object for an observe("depth") reply."""
    z = degrade(depth_m, profile=profile, seed=seed, step=step, transparent_mask=transparent_mask)
    height, width = z.shape
    return dict(camera=camera, width=width, height=height, encoding="png16", scale_m=SCALE_M,
                depth_png_base64=base64.b64encode(encode_png16(z)).decode("ascii"))
