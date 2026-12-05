"""Writes assets/builtin/textures/landscape/water_normal/water_normal.png: a
tiling tangent-space normal map of ripples for the terrain's water (water.py).

Heights are band-limited noise synthesized in the frequency domain, so they
tile exactly, folded into sharp crests (ridged noise) as wind ripples are.
Normals take the heights' periodic central differences.

Run from the repository root: python scripts/make_water_normal.py
"""

from pathlib import Path

import numpy as np
from PIL import Image

OUTPUT = Path("assets/builtin/textures/landscape/water_normal/water_normal.png")
SIZE = 512
# Cycles per tile of the longest and shortest ripples; water.py repeats the
# map every WATER_TILE_M (4 m), so ripples are 0.25 to 1.3 m long.
BAND = (3.0, 16.0)
SPECTRAL_SLOPE = -1.2
# The tangent of the steepest slopes, about 20 degrees.
TILT = 0.36
SEED = 0x57A7E5


def heights(rng: np.random.Generator) -> np.ndarray:
    k = np.fft.fftfreq(SIZE) * SIZE
    kx, ky = np.meshgrid(k, k, indexing="xy")
    radius = np.hypot(kx, ky)
    band = (radius >= BAND[0]) & (radius <= BAND[1])
    amplitude = np.where(band, np.maximum(radius, 1.0) ** SPECTRAL_SLOPE, 0.0)
    spectrum = amplitude * np.exp(2j * np.pi * rng.random((SIZE, SIZE)))
    noise = np.real(np.fft.ifft2(spectrum))
    noise /= np.std(noise)
    return -np.abs(noise)


def normals(height: np.ndarray) -> np.ndarray:
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5
    dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5
    scale = TILT / np.percentile(np.hypot(dx, dy), 99.0)
    # Texture v grows with the image row, as the terrain's bitangent (face
    # axis b) grows with its layer uv.
    n = np.stack([-dx * scale, -dy * scale, np.ones_like(height)], axis=-1)
    return n / np.linalg.norm(n, axis=-1, keepdims=True)


def main() -> None:
    n = normals(heights(np.random.default_rng(SEED)))
    texels = np.clip(np.rint((n * 0.5 + 0.5) * 255.0), 0, 255).astype(np.uint8)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(texels, "RGB").save(OUTPUT)


if __name__ == "__main__":
    main()
