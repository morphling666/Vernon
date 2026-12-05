"""Bakes the stylized day sky cube map: a saturated gradient with puffy
cumulus and a warm glow around the sun, over a soft ground below the
horizon, so the sky light (sky_light.py) bounces green-grey light up into
shadows. The scene is z-up.

python -m engine.render.stylized_sky [--size 512] [--out DIR]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[4]
OUT = REPO_ROOT / "assets/builtin/cubemaps/StylizedSky"
ASSET_ID = "cubemaps/stylized_sky"
FACES = ("posx", "negx", "posy", "negy", "posz", "negz")
FACE_KEYS = (
    "positive_x",
    "negative_x",
    "positive_y",
    "negative_y",
    "positive_z",
    "negative_z",
)

# Display-referred sRGB colors, mixed in linear light.
ZENITH = (0.22, 0.48, 0.92)
HORIZON = (0.72, 0.87, 0.98)
GROUND = (0.42, 0.50, 0.38)
SUN_GLOW = (1.0, 0.93, 0.78)
CLOUD_LIT = (1.0, 1.0, 1.0)
CLOUD_SHADE = (0.70, 0.78, 0.90)


def srgb_to_linear(c: np.ndarray) -> np.ndarray:
    c = np.asarray(c, dtype=np.float64)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(c: np.ndarray) -> np.ndarray:
    c = np.clip(c, 0.0, 1.0)
    return np.where(c <= 0.0031308, c * 12.92, 1.055 * c ** (1 / 2.4) - 0.055)


def face_directions(face: int, size: int) -> np.ndarray:
    """Unit directions of the face's texel centers, rows top to bottom, in
    the cube map convention sky_light.py's cube_face_direction follows."""
    texel = (np.arange(size) + 0.5) * (2.0 / size) - 1.0
    t, s = np.meshgrid(texel, texel, indexing="ij")
    one = np.ones_like(s)
    table = {
        0: (one, -t, -s),
        1: (-one, -t, s),
        2: (s, one, t),
        3: (s, -one, -t),
        4: (s, -t, one),
        5: (-s, -t, -one),
    }
    d = np.stack(table[face], axis=-1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


def _lattice(seed: int, cells: int) -> np.ndarray:
    return np.random.default_rng(seed).random((cells, cells))


def value_noise(x: np.ndarray, y: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """Smoothly interpolated lattice noise in [0, 1], tiling over the grid."""
    cells = grid.shape[0]
    x0 = np.floor(x).astype(np.int64)
    y0 = np.floor(y).astype(np.int64)
    fx = x - x0
    fy = y - y0
    fx = fx * fx * (3 - 2 * fx)
    fy = fy * fy * (3 - 2 * fy)
    x0 %= cells
    y0 %= cells
    x1 = (x0 + 1) % cells
    y1 = (y0 + 1) % cells
    top = grid[y0, x0] * (1 - fx) + grid[y0, x1] * fx
    bottom = grid[y1, x0] * (1 - fx) + grid[y1, x1] * fx
    return top * (1 - fy) + bottom * fy


def fbm(x: np.ndarray, y: np.ndarray, octaves: int = 5) -> np.ndarray:
    total = np.zeros_like(x)
    amplitude = 0.5
    norm = 0.0
    for octave in range(octaves):
        scale = 2.0**octave
        total += amplitude * value_noise(
            x * scale, y * scale, _lattice(17 + octave, 64)
        )
        norm += amplitude
        amplitude *= 0.5
    return total / norm


def sky_radiance(d: np.ndarray, sun: np.ndarray) -> np.ndarray:
    """Linear radiance in [0, 1] toward the unit directions `d`."""
    up = d[..., 2]
    above = np.clip(up, 0.0, 1.0)
    zenith = srgb_to_linear(ZENITH)
    horizon = srgb_to_linear(HORIZON)
    # The horizon band is narrow, as a clear sky's is.
    blend = (1.0 - above) ** 4.0
    color = zenith * (1.0 - blend[..., None]) + horizon * blend[..., None]

    cos_sun = np.clip(d @ sun, -1.0, 1.0)
    glow = (
        0.35 * np.clip(cos_sun, 0.0, 1.0) ** 24
        + 0.12 * np.clip(cos_sun, 0.0, 1.0) ** 4
    )
    color = color + srgb_to_linear(SUN_GLOW) * glow[..., None]

    # Cumulus on a flat layer above the camera: project onto the plane, so
    # clouds shrink and crowd toward the horizon.
    height = np.maximum(up, 0.02) + 0.08
    px = d[..., 0] / height * 1.6
    py = d[..., 1] / height * 1.6
    shape = fbm(px + 3.1, py - 1.7)
    coverage = np.clip((shape - 0.52) / 0.12, 0.0, 1.0)
    coverage = coverage * coverage * (3 - 2 * coverage)
    coverage *= np.clip(up / 0.06, 0.0, 1.0)
    # Lit tops toward the sun, cooler undersides: the denser, the shadier.
    detail = fbm(px * 2.3 + 11.0, py * 2.3 + 5.0, 4)
    lit = np.clip(0.55 + 0.45 * cos_sun + 0.35 * (detail - 0.5), 0.0, 1.0)
    cloud = (
        srgb_to_linear(CLOUD_SHADE) * (1 - lit[..., None])
        + srgb_to_linear(CLOUD_LIT) * lit[..., None]
    )
    color = color * (1 - coverage[..., None]) + cloud * coverage[..., None]

    # Below the horizon, a soft ground the far terrain fades into.
    below = np.clip(-up / 0.08, 0.0, 1.0)[..., None]
    ground = (
        srgb_to_linear(GROUND)
        * (0.75 + 0.25 * np.clip(1 + up, 0, 1))[..., None]
    )
    return color * (1 - below) + ground * below


def bake(size: int, out: Path, sun: np.ndarray) -> None:
    out.mkdir(parents=True, exist_ok=True)
    sun = sun / np.linalg.norm(sun)
    for face, name in enumerate(FACES):
        radiance = sky_radiance(face_directions(face, size), sun)
        pixels = np.round(linear_to_srgb(radiance) * 255.0).astype(np.uint8)
        Image.fromarray(pixels, "RGB").save(out / f"{name}.png")
    manifest = {
        "schema_version": 3,
        "type": "texture",
        "id": ASSET_ID,
        "dimension": "cube",
        "usage": "color",
        "faces": {
            key: f"{name}.png"
            for key, name in zip(FACE_KEYS, FACES, strict=True)
        },
        "streaming": "resident",
        "sampler": {
            "address_u": "clamp_to_edge",
            "address_v": "clamp_to_edge",
            "address_w": "clamp_to_edge",
            "min_filter": "linear",
            "mag_filter": "linear",
            "mipmap_mode": "linear",
        },
    }
    (out / "stylized_sky.texture.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )


# Toward the sun: high in the south-west, so shadows fall to the north-east.
SUN_DIRECTION = np.array([-0.45, -0.55, 0.70])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=int, default=512)
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args()
    bake(args.size, args.out, SUN_DIRECTION)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
