"""Read local preview artwork and render small fallbacks from supported model data."""

import math
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageOps, ImageStat

from driving_lab.content.kn5 import load_kn5

SIZE = (660, 270)
BACKGROUND = (34, 37, 42)
LINE = (222, 225, 229)
ACCENT = (216, 65, 65)


def cover_candidates(directory, kind):
    if directory is None:
        return
    names = ("preview.jpg", "preview.png", "preview.jpeg", "preview.webp")
    for folder in (directory / "ui", directory):
        for name in names:
            yield folder / name
    if kind == "track":
        yield directory / "ui/outline.png"
        yield directory / "map.png"
    else:
        skins = directory / "skins"
        if skins.is_dir():
            for skin in sorted(skins.iterdir()):
                for name in names:
                    yield skin / name
        yield directory / "ui/dlc_preview.png"


def read_artwork(path):
    # Inspect the header before decoding images from third-party folders.
    if not path.is_file() or path.stat().st_size > 48 * 1024**2:
        return None
    with Image.open(path) as source:
        if source.width * source.height > 24_000_000:
            return None
        source.draft("RGB", SIZE)
        image = ImageOps.exif_transpose(source)
        image.thumbnail(SIZE, Image.Resampling.LANCZOS)
        image = image.convert("RGBA")
        if path.name in ("outline.png", "map.png"):
            alpha = image.getchannel("A")
            if alpha.getextrema()[0] < 255 and alpha.getbbox():
                ink = ImageStat.Stat(image.convert("L"), mask=alpha).mean[0]
                paper = (216, 219, 222) if ink < 105 else BACKGROUND
                canvas = Image.new("RGBA", image.size, paper)
                canvas.alpha_composite(image)
                return canvas
        return image


def fit_points(points):
    low, high = points.min(axis=0), points.max(axis=0)
    scale = min((SIZE[0] - 48) / max(high[0] - low[0], .001),
                (SIZE[1] - 38) / max(high[1] - low[1], .001))
    return (points - (low + high) / 2) * scale + np.array(SIZE) / 2


def render_car(mesh):
    if mesh is None:
        from driving_lab.graphics.native_view import heading_marker
        geometry = heading_marker()
    else:
        # Models with embedded high-resolution textures can require many times
        # their on-disk size to decode. Artwork is preferred for these cars.
        if mesh.stat().st_size > 96 * 1024**2:
            return None
        geometry = load_kn5(mesh, textured=False)[0]

    faces_count = sum(len(part[1]) for part in geometry)
    stride = max(1, math.ceil(faces_count / 26000))
    polygons, depths, colors = [], [], []
    for vertices, indices, rgb, *_ in geometry:
        faces = np.asarray(indices).reshape(-1, 3)[::stride]
        if not len(faces):
            continue
        vertices = np.asarray(vertices)
        x, y, z = vertices.T
        # A slightly elevated front three-quarter view of the original mesh.
        u, depth = .52 * x - .854 * z, .854 * x + .52 * z
        projected = np.column_stack((u, .29 * depth - .957 * y))
        polygons.append(projected[faces])
        depths.append((.957 * depth + .29 * y)[faces].mean(axis=1))
        tri = vertices[faces]
        normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-7)
        light = .55 + .45 * np.abs(normals @ [.21, .90, .38])
        colors.append(np.clip(np.asarray(rgb) * light[:, None] + 10, 0, 255).astype(np.uint8))
    if not polygons:
        return None
    triangles = np.concatenate(polygons)
    pixels = fit_points(triangles.reshape(-1, 2)).reshape(-1, 6).round().astype(int)
    shades = np.concatenate(colors)
    image = Image.new("RGB", SIZE, BACKGROUND)
    draw = ImageDraw.Draw(image)
    for i in np.argsort(np.concatenate(depths)):
        draw.polygon(pixels[i].tolist(), fill=tuple(shades[i]))
    return image


def render_route(directory):
    if directory is None:
        t = np.arange(192) * (2 * np.pi / 192)
        x, z = 45 * (1 - np.cos(t)), 75 * np.sin(t)
    else:
        with (directory / "ai/fast_lane.ai").open("rb") as f:
            version, n, _, _ = struct.unpack("<4i", f.read(16))
            if version != 7 or not 3 <= n <= 100000:
                return None
            points = np.frombuffer(f.read(n * 20), dtype="<f4").reshape(n, 5)
        if not np.isfinite(points[:, [0, 2]]).all():
            return None
        x, z = points[:, 0], points[:, 2]
    # With +Z at the top of the map, +X is left in the AC world frame.
    points = fit_points(np.column_stack((-x, -z)))
    points = [tuple(p) for p in points[::max(1, len(points) // 4000)]]
    image = Image.new("RGB", SIZE, BACKGROUND)
    draw = ImageDraw.Draw(image)
    draw.line(points + [points[0]], fill=LINE, width=5, joint="curve")
    x, y = points[0]
    draw.ellipse((x-4, y-4, x+4, y+4), fill=ACCENT)
    return image


def library_preview(kind, item, library):
    """Return a PIL thumbnail or None. Caller runs this outside the Tk event loop."""
    if kind == "track":
        directory = item.track_dir
    else:
        folder = library.cars_dir / item.key
        directory = folder if item.key and folder.is_dir() else None
    for path in cover_candidates(directory, kind):
        try:
            image = read_artwork(path)
        except (OSError, ValueError, Image.DecompressionBombError):
            continue
        if image is not None:
            return image
    if kind == "track":
        return render_route(directory)
    return render_car(item.mesh)
