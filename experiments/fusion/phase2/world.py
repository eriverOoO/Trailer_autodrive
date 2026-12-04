"""Scenario worlds for Phase 2: textured 3D meshes + LiDAR material properties + ground truth.

World frame: x along the road (direction of the survey drive), y left, z up, metres.
The bay is on the LEFT (y > 0), as in two_structure_test.yaml (parking_side: left).

Ride-on vehicles use the real white AMG ride-on: its side silhouette was cut from a real
2026-12-01 C920 frame (phase2/assets/rideon_side_rgba.png, frame 00294 of bag 184243),
scaled to the measured 0.99 m length and extruded to the 0.55 m width from
vehicle_geometry.yaml. Real-photo textures matter: the detector was trained on that car.

Ground truth (boxes, bay) is returned separately and must only be used for evaluation.
"""
from dataclasses import dataclass, field
from pathlib import Path
import math

import cv2
import numpy as np
import trimesh
from shapely.geometry import Polygon

ASSETS = Path(__file__).resolve().parent / 'assets'
REAL = Path(__file__).resolve().parents[1] / 'runs/phase1/data/184243/frames'
CAR_L, CAR_W = .99, .55          # vehicle_geometry.yaml tractor_length / tractor_width
SCENARIOS = ('tall', 'low_car', 'cones', 'corridor', 'lobby', 'lighting', 'occlusion', 'reflective')


@dataclass
class Part:
    mesh: trimesh.Trimesh
    name: str
    label: str            # 'rideon', 'pedestal', 'cone', 'wall', 'floor', 'pillar', 'person', 'glass'
    lidar: str = 'opaque'  # 'opaque' | 'glass' (mostly pass-through) | 'specular' (dropouts)
    color: tuple = (200, 200, 200, 255)
    texture: np.ndarray = None   # RGB uint8 image, UVs stored in mesh.visual
    metallic: float = 0.
    roughness: float = .8
    alpha: float = 1.
    obstacle: bool = True        # counts as an obstacle for evaluation


@dataclass
class World:
    parts: list
    bay: dict                    # x0, x1 (free gap along x), y0 (road-facing edge), y1 (depth)
    road_y: float = 0.
    light: str = 'normal'
    meta: dict = field(default_factory=dict)

    def truth_boxes(self):
        out = []
        for p in self.parts:
            if p.obstacle:
                lo, hi = p.mesh.bounds
                out.append(dict(name=p.name, label=p.label, lo=lo.tolist(), hi=hi.tolist(), lidar=p.lidar))
        return out


# ---------------------------------------------------------------- textures
def noise_texture(base, size=512, amp=18, scale=24, seed=0, lines=None):
    rng = np.random.default_rng(seed)
    small = rng.normal(0, 1, (size // scale + 2, size // scale + 2))
    n = cv2.resize(small, (size, size), interpolation=cv2.INTER_CUBIC) + .35 * rng.normal(0, 1, (size, size))
    img = np.clip(np.asarray(base, float)[None, None, :] + amp * n[..., None], 0, 255).astype(np.uint8)
    if lines:
        for (a, b, w) in lines:
            cv2.line(img, a, b, (228, 228, 222), w)
    return img


def floor_texture(seed):
    """Grey floor with fine noise and white markings drawn in WORLD coordinates (one texture over
    the 60 x 40 m floor, ~1.5 cm/px). Rejected alternatives (see report): a tiled procedural mat
    and a tiled crop of the real field mat both made the ride-on YOLO fire at 0.6-0.9 on empty
    floor, which never happens on the real car-free frames."""
    rng = np.random.default_rng(seed)
    w, h = 4096, 2732
    s = w / 60.
    n = cv2.resize(rng.normal(0, 1, (h // 16, w // 16)), (w, h), interpolation=cv2.INTER_CUBIC)
    img = np.clip(104 + 6 * n[..., None] + 3 * rng.normal(0, 1, (h, w, 1)), 0, 255).repeat(3, 2).astype(np.uint8)

    def px(x, y):
        return int((x + 24) * s), int((y + 16) * s)
    width = max(2, int(.05 * s))
    for y in (.62, -.62):
        cv2.line(img, px(-20, y), px(30, y), (214, 214, 206), width)
    for x in np.arange(-6, 20, 2.2):
        cv2.line(img, px(x, .62), px(x, 3.0), (214, 214, 206), width)
    return img


def photo_texture(frame, rows=(0, 250)):
    img = cv2.imread(str(REAL / f'{frame:05d}.png'))
    if img is None:
        return noise_texture((150, 150, 150), seed=frame)
    return cv2.resize(cv2.cvtColor(img[rows[0]:rows[1]], cv2.COLOR_BGR2RGB), (1024, 512), interpolation=cv2.INTER_AREA)


# ---------------------------------------------------------------- primitives
def box(lo, hi, name, label, uv_scale=1., **kw):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    m = trimesh.creation.box(extents=hi - lo)
    m.apply_translation((lo + hi) / 2)
    _planar_uv(m, uv_scale)
    return Part(m, name, label, **kw)


def cylinder(cx, cy, r, z0, z1, name, label, **kw):
    m = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=48)
    m.apply_translation((cx, cy, (z0 + z1) / 2))
    _planar_uv(m, 1.)
    return Part(m, name, label, **kw)


def cone(cx, cy, h, base, name, seed):
    """Traffic cone: square base plate + cone with orange/white bands (vertex colours)."""
    body = trimesh.creation.cone(radius=base * .42, height=h - .03, sections=32)
    body.apply_translation((cx, cy, .03))
    plate = trimesh.creation.box(extents=(base, base, .03))
    plate.apply_translation((cx, cy, .015))
    m = trimesh.util.concatenate([body, plate])
    z = m.vertices[:, 2]
    col = np.where(((z > .45 * h) & (z < .62 * h))[:, None], [235, 235, 230, 255], [240, 96, 20, 255])
    m.visual = trimesh.visual.ColorVisuals(m, vertex_colors=col.astype(np.uint8))
    return Part(m, name, 'cone', roughness=.6)


def _planar_uv(m, scale):
    m.unmerge_vertices()        # shared corner vertices would average normals across faces
    v = m.vertices
    n = np.abs(m.vertex_normals)
    axis = n.argmax(1)
    uv = np.where((axis == 0)[:, None], v[:, [1, 2]], np.where((axis == 1)[:, None], v[:, [0, 2]], v[:, [0, 1]]))
    m.visual = trimesh.visual.TextureVisuals(uv=uv * scale)


# ---------------------------------------------------------------- ride-on vehicle
_RIDEON = None


def rideon_profile():
    """Silhouette polygon (x along the car, z up, metres) + RGBA side texture."""
    global _RIDEON
    if _RIDEON is None:
        rgba = cv2.imread(str(ASSETS / 'rideon_side_rgba.png'), cv2.IMREAD_UNCHANGED)
        mask = (rgba[..., 3] > 127).astype(np.uint8)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        c = max(contours, key=cv2.contourArea)
        c = cv2.approxPolyDP(c, 2.0, True)[:, 0, :].astype(float)
        h, w = mask.shape
        s = CAR_L / w
        poly = np.c_[c[:, 0] * s, (h - c[:, 1]) * s]   # x right, z up, origin at bottom-left
        tex = cv2.cvtColor(rgba[..., :3], cv2.COLOR_BGR2RGB)
        # Fill transparent pixels with body white so unmasked UV bleed looks like paint.
        tex[mask == 0] = (236, 236, 236)
        # GL_UNPACK_ALIGNMENT is 4: odd row strides shear the texture. Resample to 1024x512.
        tex = cv2.resize(tex, (1024, 512), interpolation=cv2.INTER_AREA)
        _RIDEON = poly, tex, h * s
    return _RIDEON


def rideon(x0, y0, z0, name, facing=1, chrome=False):
    """Ride-on with body footprint [x0, x0+0.99] x [y0, y0+0.55], wheels touching z0."""
    poly, tex, height = rideon_profile()
    shape = Polygon(poly).buffer(0)
    body = trimesh.creation.extrude_polygon(shape, CAR_W)      # extrudes along +z
    # polygon (x, z) -> world: x, y=extrusion, z
    body.vertices = body.vertices[:, [0, 2, 1]]
    body.invert()  # the axis swap above mirrors the mesh; restore outward normals
    if facing < 0:
        body.vertices[:, 0] = CAR_L - body.vertices[:, 0]
        body.invert()
    uv = np.c_[body.vertices[:, 0] / CAR_L, body.vertices[:, 2] / height]   # verified with a UV gradient probe
    if facing < 0:
        uv[:, 0] = 1 - uv[:, 0]
    # Road-facing side (y=0) shows the photo; far side mirrored. Caps/top get edge texels (white).
    body.visual = trimesh.visual.TextureVisuals(uv=uv)
    body.apply_translation((x0, y0, z0))
    seat = trimesh.creation.box(extents=(.30, .40, .20))
    seat.apply_translation((x0 + (.42 if facing > 0 else .57), y0 + CAR_W / 2, z0 + height + .06))
    _planar_uv(seat, 1.)
    kw = dict(metallic=.95, roughness=.08, lidar='specular') if chrome else dict(roughness=.35)
    return [Part(body, name, 'rideon', texture=tex, **kw),
            Part(seat, name + '_seat', 'rideon', color=(30, 30, 32, 255), roughness=.6,
                 lidar='specular' if chrome else 'opaque')]


# ---------------------------------------------------------------- scenarios
def build(name, seed):
    rng = np.random.default_rng(seed)
    gap = 3.6 + rng.uniform(-.15, .15)
    x1 = 2.0 + rng.uniform(-.10, .10)
    y0 = 1.25 + rng.uniform(-.06, .06)             # road-facing edge; ~1.0 m camera range as in field frame 294
    x2 = x1 + CAR_L + gap
    floor = trimesh.creation.box(extents=(60, 40, .02)).apply_translation((6, 4, -.01))
    floor.visual = trimesh.visual.TextureVisuals(uv=np.c_[(floor.vertices[:, 0] + 24) / 60, (floor.vertices[:, 1] + 16) / 40])
    parts = [Part(floor, 'floor', 'floor', texture=floor_texture(seed), obstacle=False)]
    meta = dict(gap=gap, x1=x1, x2=x2, y0=y0, pedestal_h=None)

    def pair(z0, ped_h, ped_r, chrome_first=False):
        out = []
        for i, (x, f) in enumerate(((x1, 1), (x2, -1))):
            out += rideon(x, y0, z0, f'rideon{i + 1}', facing=f, chrome=chrome_first and i == 0)
            if ped_h:
                out.append(cylinder(x + CAR_L / 2, y0 + CAR_W / 2, ped_r, 0, ped_h, f'pedestal{i + 1}', 'pedestal',
                                    color=(70, 98, 92, 255), roughness=.5))
        return out

    standard = dict(z0=.45, ped_h=.45, ped_r=.25)    # body 0.45-0.77 m crosses the 0.687 m scan plane
    wall_y = y0 + 1.60
    back = photo_texture((0, 24, 48, 216, 240)[int(seed) % 5])   # field frames without ride-ons
    def wall(features=True):
        """Back wall. With features (all scenarios except corridor): pilasters at irregular
        spacing and a few planter boxes, so 2D scan matching is well-conditioned as in the real
        lobby. corridor keeps a uniform wall on purpose (SLAM-degenerate case)."""
        out = [box((-12, wall_y, 0), (26, wall_y + .2, 2.6), 'back_wall', 'wall', uv_scale=1 / 2.6,
                   texture=back, roughness=.9)]
        if features:
            # Shallow pilasters (5-9 cm) at irregular spacing: corners for scan matching, but below
            # two_structure_test.yaml pair_structure_protrusion_m (0.15 m) so the bay detector does
            # not split them off the wall as parking structures. (A first version with 0.12-0.25 m
            # pilasters and 0.45 m planters created spurious structure pairs - see report.)
            x, i = -11., 0
            while x < 25:
                d = rng.uniform(.05, .09)
                out.append(box((x, wall_y - d, 0), (x + rng.uniform(.3, .5), wall_y, 2.6), f'pilaster{i}', 'wall',
                               color=(222, 222, 216, 255), roughness=.8))
                x += rng.uniform(.9, 1.8)
                i += 1
        return out
    light = 'normal'
    if name == 'tall':
        # Structures whose body is ABOVE the scan plane on slim pedestals: LiDAR sees only the pedestals.
        parts += pair(.74, .74, .16)
        parts += wall()
        meta['pedestal_h'] = .74
    elif name == 'low_car':
        parts += pair(0., 0., 0.)                    # whole vehicle below 0.687 m
        parts += wall()
    elif name == 'cones':
        # Sparse features: bay marked by four 0.45 m cones, no vehicles, no wall.
        for i, (cx, cy) in enumerate(((x1 + CAR_L - .15, y0 + .15), (x1 + CAR_L - .15, y0 + 1.0),
                                      (x2 + .15, y0 + .15), (x2 + .15, y0 + 1.0))):
            parts.append(cone(cx, cy, .45, .28, f'cone{i + 1}', seed))
        meta['cones'] = True
    elif name == 'corridor':
        parts += pair(**standard)
        parts += wall(features=False)
        parts.append(box((-12, -1.6, 0), (26, -1.4, 2.6), 'right_wall', 'wall', uv_scale=1 / 2.6,
                         texture=noise_texture((176, 172, 160), seed=seed + 1), roughness=.9))
    elif name == 'lobby':
        # Wide open: no wall within LiDAR range (12 m); a few distant pillars only.
        parts += pair(**standard)
        for i, (px, py) in enumerate(((-3, 8.5), (5.5, 9.5), (12, 8.0))):
            parts.append(cylinder(px, py, .35, 0, 3.0, f'pillar{i}', 'pillar', color=(232, 160, 40, 255)))
        parts.append(box((-20, 14.5, 0), (30, 14.7, 4), 'far_wall', 'wall', uv_scale=1 / 4, texture=back))
    elif name == 'lighting':
        parts += pair(**standard)
        parts += wall()
        light = 'varying'
    elif name == 'occlusion':
        parts += pair(**standard)
        parts += wall()
        parts.append(cylinder(x2 + .30, y0 - .55, .22, 0, 2.6, 'pillar_occluder', 'pillar', color=(235, 235, 235, 255)))
        parts.append(box((x1 + .25, y0 - .38, 0), (x1 + .65, y0 - .16, 1.70), 'person', 'person',
                         color=(35, 38, 48, 255)))
    elif name == 'reflective':
        # Glass showcase as second structure, chrome-wrapped ride-on as first.
        parts += pair(**standard, chrome_first=True)[:3]   # chrome ride-on (body + seat) + its pedestal
        parts.append(box((x2, y0, 0), (x2 + CAR_L, y0 + CAR_W, .95), 'glass_case', 'glass', color=(200, 225, 235, 255),
                         alpha=.18, roughness=.05, lidar='glass'))
        parts += wall()
    else:
        raise ValueError(name)
    if name in ('tall', 'low_car', 'lighting', 'occlusion', 'reflective'):
        # Far side of the road, within G6 range: without it the road is never observed (the G6
        # reports 0 = no return, which Cartographer drops) and the unchanged planner, which treats
        # unknown as occupied, has no space to manoeuvre. corridor has its own wall; lobby and
        # cones stay open on purpose (unobserved road is part of those cases).
        parts.append(box((-12, -3.4, 0), (26, -3.2, 2.6), 'right_wall', 'wall', uv_scale=1 / 2.6,
                         texture=noise_texture((176, 172, 160), seed=seed + 7), roughness=.9))
        x = -11.
        while x < 25:
            parts.append(box((x, -3.2, 0), (x + rng.uniform(.3, .5), -3.2 + rng.uniform(.05, .09), 2.6),
                             f'pilaster_r{int(x * 10)}', 'wall', color=(222, 222, 216, 255), roughness=.8))
            x += rng.uniform(.9, 1.8)
    if name in ('tall', 'low_car', 'lighting', 'occlusion', 'reflective', 'corridor'):
        # Close the room ~6 m beyond the survey start/end. Otherwise beams along the road return
        # nothing within the G6's 12 m (reported as 0 and dropped by Cartographer), the space ahead
        # stays unknown, and the unchanged planner (unknown = occupied) cannot stage forward.
        y_lo = -1.6 if name == 'corridor' else -3.4
        for i, xe in enumerate((-7.0, x2 + CAR_L + 7.5)):
            parts.append(box((xe, y_lo, 0), (xe + .2, wall_y + .2, 2.6), f'end_wall{i}', 'wall', uv_scale=1 / 2.6,
                             texture=noise_texture((170, 168, 160), seed=seed + 11 + i), roughness=.9))
    bay = dict(x0=x1 + CAR_L, x1=x2, y0=y0, y1=y0 + 1.10)
    return World(parts, bay, light=light, meta=meta)


def footprint_grid(world, origin, shape, res, h_max=1.2):
    """GT occupancy for evaluation: 2D convex hull of each obstacle's geometry below h_max.
    All obstacles here are convex in plan view (boxes, cylinders, cones, extruded ride-ons)."""
    from shapely import contains_xy
    from shapely.geometry import MultiPoint
    occ = np.zeros(shape, bool)
    yy, xx = np.indices(shape)
    X, Y = origin[0] + (xx + .5) * res, origin[1] + (yy + .5) * res
    for p in world.parts:
        if not p.obstacle:
            continue
        v = p.mesh.vertices
        v = v[v[:, 2] <= h_max]
        if len(v) < 3:
            continue
        hull = MultiPoint(v[:, :2]).convex_hull
        mx, my, Mx, My = hull.bounds
        sel = (X >= mx - res) & (X <= Mx + res) & (Y >= my - res) & (Y <= My + res)
        if sel.any():
            occ[sel] |= contains_xy(hull.buffer(res / 2), X[sel], Y[sel])
    return occ
