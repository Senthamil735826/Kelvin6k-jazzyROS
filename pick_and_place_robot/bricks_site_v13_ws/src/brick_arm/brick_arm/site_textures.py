"""Textures and ground meshes for the building site (media/).

Writes tileable albedo and normal maps (gravel, concrete, clay brick, pallet
wood, sand, painted container steel, a stack of bricks) made from filtered
noise, and two flat meshes whose texture repeats every 2 m. The files are in
the package already; run this only to change them (from src/brick_arm):
    ros2 run brick_arm make_site_textures media
Needs numpy and Pillow (sudo apt install python3-numpy python3-pil).
"""
import os
import sys

import numpy as np
from PIL import Image

OUT = 'media'
rng = np.random.default_rng(7)     # fixed seed: the same textures every run


def noise(n, beta, m=None):
    """Periodic 1/f^beta noise in [0, 1], n x m."""
    m = m or n
    w = rng.normal(size=(n, m))
    fx = np.fft.fftfreq(n)[:, None]
    fy = np.fft.fftfreq(m)[None, :]
    f = np.sqrt(fx ** 2 + fy ** 2)
    f[0, 0] = 1
    out = np.real(np.fft.ifft2(np.fft.fft2(w) / f ** beta))
    out -= out.min()
    return out / out.max()


def specks(n, count, rmin, rmax, m=None):
    """Periodic random round specks: height field in [0, 1]."""
    m = m or n
    h = np.zeros((n, m))
    yy, xx = np.mgrid[0:n, 0:m]
    for _ in range(count):
        cy, cx = rng.uniform(0, n), rng.uniform(0, m)
        r = rng.uniform(rmin, rmax)
        dy = np.minimum(abs(yy - cy), n - abs(yy - cy))       # wraps round: tileable
        dx = np.minimum(abs(xx - cx), m - abs(xx - cx))
        d = np.sqrt(dx ** 2 + dy ** 2)
        h = np.maximum(h, np.clip(1 - (d / r) ** 2, 0, 1) * rng.uniform(0.5, 1))
    return h


def save(name, rgb):
    img = Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8))
    img.save(f'{OUT}/textures/{name}.png', optimize=True)


def normal_map(name, h, strength):
    gx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * strength
    gy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) * strength
    nrm = np.dstack([-gx, gy, np.ones_like(h)])
    nrm /= np.linalg.norm(nrm, axis=2, keepdims=True)
    save(name, nrm * 0.5 + 0.5)


def colour(base, v, spread):
    rgb = np.dstack([np.full(v.shape, c) for c in base])
    return rgb * (1 - spread / 2 + spread * v[..., None])


def make_textures():
    """Write every texture into OUT/textures."""
    # Ground: compacted site gravel and soil
    n = 512
    v = 0.55 * noise(n, 1.6) + 0.25 * noise(n, 0.9)
    peb = specks(n, 900, 1.5, 4.5)
    g = colour((0.50, 0.45, 0.38), v, 0.55)
    tone = rng.uniform(0.75, 1.25, size=(n, n))
    stones = np.dstack([0.62 * tone, 0.59 * tone, 0.55 * tone])
    g = g * (1 - 0.35 * peb[..., None]) + 0.35 * peb[..., None] * stones
    g *= 0.9 + 0.1 * noise(n, 2.5)[..., None]
    save('ground_gravel', g)
    normal_map('ground_gravel_normal', 0.6 * v + peb, 4.0)

    # Concrete slab
    v = 0.6 * noise(n, 2.2) + 0.4 * noise(n, 0.7)
    pores = specks(n, 500, 0.6, 1.4)
    c = colour((0.66, 0.65, 0.62), v, 0.22) * (1 - 0.35 * pores[..., None])
    # formwork joints every 1/2 texture (the slab tiles 2 m, so a joint every 1 m)
    for k in (0, n // 2):
        c[k:k + 2, :, :] *= 0.62
        c[:, k:k + 2, :] *= 0.62
    save('concrete', c)
    normal_map('concrete_normal', 0.4 * v - pores, 3.0)

    # Clay brick face: neutral light, the brick's own colour tints it
    m = 256
    v = 0.5 * noise(m, 1.4, 128) + 0.5 * noise(m, 0.6, 128)
    pores = specks(m, 160, 0.5, 1.3, 128)
    b = 0.80 + 0.28 * (v[..., None] - 0.5) - 0.28 * pores[..., None]
    b = np.repeat(b, 3, axis=2)
    save('brick', b)
    normal_map('brick_normal', 0.5 * v - pores, 5.0)

    # Pallet wood: planks along u
    m = 256
    grain = noise(m, 1.2, m)
    streak = np.sin(np.linspace(0, 40 * np.pi, m))[:, None] * 0.5 + 0.5
    w = colour((0.68, 0.53, 0.35), 0.6 * grain + 0.4 * streak * noise(m, 2.0), 0.5)
    save('wood', w)

    # Sand
    v = 0.6 * noise(n, 1.3) + 0.4 * noise(n, 0.5)
    save('sand', colour((0.78, 0.68, 0.50), v, 0.30))

    # Painted corrugated steel (site container): vertical ribs
    m = 256
    rib = (np.sin(np.linspace(0, 24 * np.pi, m)) * 0.5 + 0.5)[None, :] * np.ones((m, 1))
    dirt = noise(m, 1.8)
    p = colour((0.20, 0.36, 0.30), 0.55 * rib + 0.45 * dirt, 0.45)
    save('container', p)
    normal_map('container_normal', rib, 6.0)

    # A stack of bricks seen from the side (pallet loads): courses with mortar-free gaps
    W, H = 512, 256
    img = np.zeros((H, W, 3))
    rows, per = 8, 4
    for r in range(rows):
        off = (W // per // 2) * (r % 2)
        for k in range(-1, per + 1):
            x0 = k * W // per + off
            x1 = x0 + W // per - 4
            y0 = r * H // rows
            y1 = y0 + H // rows - 3
            tint = np.array([0.62, 0.24, 0.13]) * rng.uniform(0.8, 1.15)
            a, b2 = max(x0, 0), min(x1, W)
            if b2 > a:
                img[y0:y1, a:b2] = tint
    img *= (0.85 + 0.3 * noise(H, 1.5, W))[..., None]
    img[img.sum(axis=2) == 0] = (0.12, 0.09, 0.08)
    save('brick_stack', img)


def quad_obj(path, size, tile):
    """A flat size x size m square at z=0 whose texture repeats every `tile` m."""
    h, t = size / 2, size / tile
    with open(path, 'w') as f:
        f.write(f'# {size} m square, texture every {tile} m\n')
        for x, y in ((-h, -h), (h, -h), (h, h), (-h, h)):
            f.write(f'v {x} {y} 0\n')
        for u, v in ((0, 0), (t, 0), (t, t), (0, t)):
            f.write(f'vt {u} {v}\n')
        f.write('vn 0 0 1\nf 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')


def main(argv=None):
    global OUT
    argv = sys.argv[1:] if argv is None else argv
    OUT = argv[0] if argv else 'media'
    os.makedirs(f'{OUT}/textures', exist_ok=True)
    os.makedirs(f'{OUT}/meshes', exist_ok=True)
    make_textures()
    quad_obj(f'{OUT}/meshes/ground_80m.obj', 80.0, 2.0)
    quad_obj(f'{OUT}/meshes/slab_10m.obj', 10.0, 2.0)
    print(f'wrote textures and meshes in {OUT}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
