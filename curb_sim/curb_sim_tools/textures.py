"""
Textures of the generated worlds: small tileable images made from noise, so
that the package needs no image from elsewhere.

Asphalt, concrete and grass are 512 x 512 pixels for 4 m x 4 m (materials that
follow the world axes), the curb and the pavement 512 x 512 pixels for
1 m x 1 m (their texture coordinates are metres along and across the road),
the road divider 512 x 512 pixels for 2 m x 2 m, and a facade 512 x 256 pixels
for one bay of 4 m of one storey of 3 m, with two windows.
"""

import functools
import os

import numpy as np

SIZE = 512


def _smooth_noise(rng, cutoff, size=SIZE):
    """
    Random field without features finer than size / cutoff pixels, periodic in
    both directions, scaled to zero mean and unit standard deviation.
    """
    spectrum = np.fft.fft2(rng.standard_normal((size, size)))
    f = np.fft.fftfreq(size) * size
    radius = np.hypot(*np.meshgrid(f, f, indexing='ij'))
    field = np.fft.ifft2(spectrum * np.exp(-(radius / cutoff) ** 2)).real
    return (field - field.mean()) / field.std()


def _image(base, shade):
    """RGB image: the colour base (r, g, b) times (1 + shade) per pixel."""
    rgb = np.asarray(base, dtype=float)[None, None, :] * (1.0 + shade[:, :, None])
    return np.clip(rgb, 0, 255).astype(np.uint8)


def asphalt(rng):
    grain = rng.standard_normal((SIZE, SIZE))
    stones = (rng.random((SIZE, SIZE)) > 0.988) * rng.uniform(0.25, 0.7, (SIZE, SIZE))
    return _image((66, 66, 69), 0.075 * grain + stones + 0.04 * _smooth_noise(rng, 6))


def concrete(rng):
    grain = rng.standard_normal((SIZE, SIZE))
    return _image((150, 149, 144), 0.035 * grain + 0.04 * _smooth_noise(rng, 5))


def grass(rng):
    """Mown grass: fine blades, patches of a few centimetres, faint large clouds."""
    blades = _smooth_noise(rng, 150)          # about 3 cm
    tufts = _smooth_noise(rng, 45)            # about 10 cm
    clouds = _smooth_noise(rng, 3)            # more than a metre: kept faint, or
    #                                           the repetition every 4 m shows
    shade = 0.085 * blades + 0.07 * tufts + 0.025 * clouds
    image = _image((92, 128, 60), shade).astype(float)
    # Dry tufts are more yellow, lush ones darker and bluer.
    dry = np.clip(_smooth_noise(rng, 30), -2, 2)
    image[:, :, 0] += 7.0 * dry
    image[:, :, 2] -= 4.0 * dry
    return np.clip(image, 0, 255).astype(np.uint8)


def curb(rng):
    """One curb stone: u (columns) along the road, with a joint at u = 0."""
    shade = 0.03 * rng.standard_normal((SIZE, SIZE)) + 0.03 * _smooth_noise(rng, 4)
    shade[:, :4] -= 0.38
    shade[:, 4:7] -= 0.12
    return _image((196, 193, 184), shade)


def sidewalk(rng):
    """Slabs of 0.5 m x 0.25 m in a running bond: u (columns) along the road."""
    shade = 0.035 * rng.standard_normal((SIZE, SIZE)) + 0.03 * _smooth_noise(rng, 5)
    rows, row_height, slab_width = 4, SIZE // 4, SIZE // 2
    for row in range(rows):
        top = row * row_height
        shift = slab_width // 2 if row % 2 else 0
        for slab in range(2):
            left = (slab * slab_width + shift) % SIZE
            columns = np.arange(left, left + slab_width) % SIZE
            shade[top:top + row_height, columns] += rng.uniform(-0.05, 0.05)
            shade[top:top + row_height, columns[:3]] -= 0.22   # joint across the row
        shade[top:top + 3, :] -= 0.22                          # joint between the rows
    return _image((172, 168, 160), shade)


def divider(rng):
    """
    One piece of a road divider of orange plastic, 2 m long: u (columns) along
    the road with a joint at u = 0, v around the cross-section from the foot of
    its face, with a white reflective stripe on the upper part of the face.
    """
    shade = 0.012 * rng.standard_normal((SIZE, SIZE)) + 0.025 * _smooth_noise(rng, 4)
    image = _image((232, 112, 28), shade).astype(float)
    # Row 0 is v = 1 (the image is stored from the top): 2 m of the section.
    top, bottom = SIZE - int(0.66 / 2.0 * SIZE), SIZE - int(0.52 / 2.0 * SIZE)
    image[top:bottom, 40:-40] = (236, 236, 232)
    image[:, :6] *= 0.35
    image[:, 6:12] *= 0.75
    return np.clip(image, 0, 255).astype(np.uint8)


#: Wall colours of the facades (plaster, concrete, brick).
FACADE_WALLS = {'a': (222, 208, 178), 'b': (188, 192, 196), 'c': (168, 112, 88)}


def facade(rng, wall):
    """
    One bay of one storey of a building: two windows in a wall of the colour
    wall. The image is the same upside down and mirrored, so it does not
    matter which way a mesh maps it.
    """
    quarter = SIZE // 4
    # Mostly grain: larger stains would show the mirroring below.
    shade = (0.022 * rng.standard_normal((quarter, quarter))
             + 0.008 * _smooth_noise(rng, 5, quarter))
    image = _image(wall, shade).astype(float)
    image[:3, :] *= 0.80                              # the joint between two storeys
    # A quarter of the tile holds a quarter of a window: 0.6 m x 0.75 m of
    # glass in a light frame, with a mullion on both axes of the window.
    width, height = int(0.6 / 2.0 * quarter * 2), int(0.75 / 1.5 * quarter)
    left, top = quarter - width, quarter - height
    image[top:, left:] = (236, 234, 226)
    glass = np.asarray((50, 66, 86), dtype=float) * (
        1.0 + 0.05 * _smooth_noise(rng, 3, quarter)[top + 7:quarter - 3, left + 6:quarter - 2,
                                                    None])
    image[top + 7:quarter - 3, left + 6:quarter - 2] = glass
    image = np.clip(image, 0, 255).astype(np.uint8)
    # Mirror the quarter into a window, then repeat the window for the bay.
    half = np.concatenate((image, image[:, ::-1]), axis=1)
    window = np.concatenate((half, half[::-1]), axis=0)
    return np.concatenate((window, window), axis=1)


TEXTURES = {
    'curb_sim_asphalt.jpg': asphalt,
    'curb_sim_concrete.jpg': concrete,
    'curb_sim_grass.jpg': grass,
    'curb_sim_curb.jpg': curb,
    'curb_sim_sidewalk.jpg': sidewalk,
    **{f'curb_sim_facade_{key}.jpg': functools.partial(facade, wall=wall)
       for key, wall in FACADE_WALLS.items()},
    'curb_sim_divider.jpg': divider,
}


def write_textures(directory, seed=7):
    """Writes the textures as JPEG files; returns their paths. Needs Pillow."""
    from PIL import Image

    os.makedirs(directory, exist_ok=True)
    paths = []
    for index, (name, make) in enumerate(TEXTURES.items()):
        path = os.path.join(directory, name)
        Image.fromarray(make(np.random.default_rng(seed + index))).save(
            path, quality=90, subsampling=0)
        paths.append(path)
    return paths
