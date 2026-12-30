"""Opt-in two-structure bay geometry; no rear wall required, no invented free cells.

A measured wall behind the gap (e.g. structures standing against a building wall)
sets the bay's inner edge; without one the configured depth is used.
"""

from dataclasses import dataclass, replace
import math

import numpy as np
from scipy.ndimage import binary_dilation, find_objects, label
from scipy.spatial import cKDTree

from .bootstrap import load
load()
from tractor_local_parking_gap_detector import GapObservation
from tractor_parking_perception import Target
from tractor_trailer_model import transform


@dataclass(frozen=True)
class PairConfig:
    slot_width: float = 1.10  # Lateral depth, not longitudinal vehicle length.
    min_gap_length: float = 2.60
    max_gap_length: float = 6.0
    min_lateral_m: float = .55
    max_lateral_m: float = 6.0
    min_longitudinal_m: float = -5.0
    max_longitudinal_m: float = 35.0
    max_heading_deg: float = 10.0
    cluster_join_m: float = .10
    max_structure_extent_m: float = 3.0
    min_structure_cells: int = 3
    interior_margin_m: float = .10
    camera_match_distance_m: float = .20
    # Interior tolerance: isolated occupied specks of at most this many connected cells
    # (LiDAR noise) and this fraction of unobserved cells. The planner's own footprint
    # clearance check still decides whether the rig fits.
    max_speck_cells: int = 2
    max_unknown_fraction: float = .10
    # A structure standing against a wall must stick out from it toward the road by at
    # least this much to be split off the wall (structures are >= 0.30 m deep).
    structure_protrusion_m: float = .15
    # Rear boundary evidence: walls (runs longer than max_structure_extent_m) or recessed
    # wall pieces at least this long. Shorter objects inside the bay stay obstacles.
    min_wall_piece_m: float = 1.0
    # Hand-push survey: an occupied group in the same roadside row within this distance of
    # a structure belongs to it (e.g. a bumper or base split off at 5 cm). Measuring the bay
    # from the merged edge keeps that object outside the bay instead of inside it.
    endpoint_merge_m: float = .30

    def __post_init__(self):
        if not all(math.isfinite(float(v)) for v in vars(self).values()):
            raise ValueError('Two-structure parameters must be finite')
        if not (self.slot_width > 2*self.interior_margin_m > 0
                and 0 < self.min_gap_length < self.max_gap_length
                and 0 <= self.min_lateral_m < self.max_lateral_m
                and self.min_longitudinal_m < self.max_longitudinal_m
                and 0 < self.max_heading_deg <= 30
                and self.cluster_join_m > 0 and self.max_structure_extent_m > 0
                and self.min_structure_cells >= 3 and self.camera_match_distance_m > 0
                and self.max_speck_cells >= 0 and 0 <= self.max_unknown_fraction < 1
                and self.structure_protrusion_m > 0 and self.min_wall_piece_m > 0
                and self.endpoint_merge_m >= 0):
            raise ValueError('Invalid two-structure dimensions or thresholds')


@dataclass
class PairTarget(Target):
    depth_observed: bool = True


@dataclass
class PairObservation(GapObservation):
    lidar_target: Target | None = None
    components: tuple = ()
    free_fraction: float = 0.0
    camera_confirmed: bool = False
    camera_aid: bool = False           # approximate camera sightings saw a car at both structures
    projected_pair: bool = False      # repeated estimated scan groups at both ends
    rear_wall: bool = False            # bay inner edge set by a measured wall/boundary
    rear_depth_m: float | None = None  # entrance -> measured rear boundary
    walls: tuple = ()                  # long occupied runs (walls) in the left window
    structures: int = 0                # structure candidates found
    narrow: bool = False
    interior_recheck: bool = False
    rejected_pairs: tuple = ()         # (gap_length_m or None, reason) of pairs not used


def camera_sees_structure(points, sightings, lateral=(.5, 1.8), half_length=.35,
                          minimum_cars=3, minimum_ratio=.6):
    """Approximate camera aid that needs no camera-LiDAR calibration.

    The camera looks roughly to the left of the LiDAR. Each sighting (x, y, heading, car)
    is the LiDAR pose at an image time and whether the detector saw a ride-on car; it
    covers a strip half_length along the heading, lateral metres to the left. A structure
    is seen as a car when enough car sightings, and mostly car sightings, cover it.
    On the 2026-12-01 recording a car image had map cells in this strip in 79% of frames,
    an empty image in 4%. Aid only: it never gates detection, planning or motion.
    """
    points = np.asarray(points, dtype=float)[:, :2]
    sightings = np.asarray(sightings, dtype=float).reshape(-1, 4)
    if not len(points) or not len(sightings):
        return False
    # Only sightings near the structure can cover it; this keeps the matrix small.
    reach = half_length+lateral[1]
    low, high = points.min(axis=0)-reach, points.max(axis=0)+reach
    near = sightings[np.all((sightings[:, :2] >= low) & (sightings[:, :2] <= high), axis=1)]
    if not len(near):
        return False
    c, s = np.cos(near[:, 2])[:, None], np.sin(near[:, 2])[:, None]
    dx, dy = points[None, :, 0]-near[:, 0, None], points[None, :, 1]-near[:, 1, None]
    along, left = c*dx+s*dy, -s*dx+c*dy
    covered = np.count_nonzero((np.abs(along) < half_length) & (left > lateral[0]) & (left < lateral[1]),
                               axis=1) >= 3
    car = near[:, 3] > .5
    cars = int(np.count_nonzero(covered & car))
    empty = int(np.count_nonzero(covered & ~car))
    return cars >= minimum_cars and cars >= minimum_ratio*(cars+empty)


def same_bay(first, second, *, center_limit=.15, length_limit=.20):
    from tractor_trailer_model import wrap
    return (np.linalg.norm(first.center-second.center) < center_limit
            and abs(wrap(first.heading-second.heading)) < math.radians(2)
            and abs(first.length-second.length) < length_limit
            and abs(first.width-second.width) < .15)


def camera_confirms_pair(components, evidence, distance=.20):
    """Require separate, spatially unambiguous image/scan groups for both objects.

    Evidence may come from different frames during a survey. A broad image
    region spanning both structures cannot confirm either one.
    """
    confirmed = set()
    trees = [cKDTree(points) for points in components]
    for points in evidence:
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.isfinite(points).all():
            continue
        matches = [i for i, tree in enumerate(trees)
                   if np.mean(tree.query(points)[0] <= distance) >= .8]
        # Even a minority on the other structure makes an association ambiguous.
        touched = [i for i, tree in enumerate(trees)
                   if np.any(tree.query(points)[0] <= distance)]
        if len(matches) == 1 and len(touched) == 1:
            confirmed.add(matches[0])
    return confirmed == {0, 1}


def observed_interior(grid, target, margin, max_unknown_fraction=0.0, max_speck_cells=0):
    """Check every raster cell intersecting the inset interior.

    Returns (ok, free_fraction, unknown_fraction, largest_blob). An occupied cell is
    tolerated only if its whole 8-connected occupied group has at most max_speck_cells
    cells; unknown cells are tolerated up to max_unknown_fraction. The blob size is
    None when the interior cannot be evaluated on this map.
    """
    corners = target.polygon()
    ij = grid.world_to_cell(corners)
    lo, hi = ij.min(axis=0)-1, ij.max(axis=0)+2
    if np.any(lo < 0) or hi[0] > grid.width or hi[1] > grid.height:
        return False, 0.0, 1.0, None
    jj, ii = np.mgrid[lo[1]:hi[1], lo[0]:hi[0]]
    xy = grid.cell_to_world(np.c_[ii.ravel(), jj.ravel()])
    local = transform(xy-target.center, [0, 0], -target.heading)
    # Include cell footprints at the inset boundary, not only point samples.
    pad = grid.resolution/math.sqrt(2)
    keep = ((np.abs(local[:, 0]) <= target.length/2-margin+pad)
            & (np.abs(local[:, 1]) <= target.width/2-margin+pad))
    rows, cols = jj.ravel()[keep], ii.ravel()[keep]
    values = grid.data[rows, cols]
    if not len(values):
        return False, 0.0, 1.0, None
    free = (values >= 0) & (values < 50)
    unknown = float(np.mean(values < 0))
    largest = 0
    occupied = values >= 50
    if occupied.any():
        # Size whole occupied groups in a window wide enough that a group cut by the
        # window edge already exceeds the speck limit.
        extra = int(max_speck_cells)+1
        r0, c0 = max(lo[1]-extra, 0), max(lo[0]-extra, 0)
        window = grid.data[r0:min(hi[1]+extra, grid.height), c0:min(hi[0]+extra, grid.width)] >= 50
        labels, _ = label(window, structure=np.ones((3, 3), dtype=bool))
        sizes = np.bincount(labels.ravel())
        largest = int(sizes[labels[rows[occupied]-r0, cols[occupied]-c0]].max())
    ok = largest <= max_speck_cells and unknown <= max_unknown_fraction
    return bool(ok), float(np.mean(free)), unknown, largest


def inset_free_bay(grid, target, minimum_length, minimum_width):
    """Keep an observed bay's free rectangle or shrink it along one axis.

    Along the lateral axis first (to keep room for the longitudinal maneuver), then the
    longitudinal one, the longest stretch clear of every blocked cell is kept. Both edges
    may move: a boundary cell of a parked structure grazing one end must not prevent
    trimming an object near the other end. Every blocked cell stays outside the result
    by at least half a cell.
    """
    indices = grid.world_to_cell(target.polygon())
    lo, hi = indices.min(axis=0)-1, indices.max(axis=0)+2
    if np.any(lo < 0) or hi[0] > grid.width or hi[1] > grid.height:
        return None
    cells = np.argwhere(grid.blocked[lo[1]:hi[1], lo[0]:hi[0]])
    points = grid.cell_to_world(cells[:, ::-1]+lo)
    local = transform(points-target.center, [0, 0], -target.heading)
    size = np.array([target.length, target.width])
    angle = target.heading-grid.origin[2]
    pad = grid.resolution/2*(abs(math.cos(angle))+abs(math.sin(angle)))
    blocked = local[np.all(np.abs(local) <= size/2+pad, axis=1)]
    if not len(blocked):
        return target
    minimum = (minimum_length, minimum_width)
    extent = pad+grid.resolution/2
    for axis in (1, 0):
        start, best = -size[axis]/2, (0., None)
        for centre in np.sort(blocked[:, axis]):
            if centre-extent-start > best[0]:
                best = (centre-extent-start, (start, centre-extent))
            start = max(start, centre+extent)
        if size[axis]/2-start > best[0]:
            best = (size[axis]/2-start, (start, size[axis]/2))
        length, span = best
        if span is None or length < minimum[axis]:
            continue
        reduced = size.copy()
        reduced[axis] = length
        shift = np.zeros(2)
        shift[axis] = (span[0]+span[1])/2
        return replace(target, center=transform([shift], target.center, target.heading)[0],
                       length=reduced[0], width=reduced[1])
    return None


def pair_still_observed(grid, components):
    """Require fresh occupied support near each of the saved boundary clusters."""
    if len(components) != 2:
        return False
    offsets = np.array([(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)])
    for points in components:
        cells = grid.world_to_cell(points)[:, None, :]+offsets
        x, y = cells[..., 0], cells[..., 1]
        inside = (x >= 0) & (x < grid.width) & (y >= 0) & (y < grid.height)
        occupied = np.zeros(inside.shape, dtype=bool)
        occupied[inside] = grid.occupied[y[inside], x[inside]]
        if np.count_nonzero(occupied.any(axis=1)) < max(3, math.ceil(len(points)/2)):
            return False
    return True


def recover_bay_rectangle(grid, reference, observation, minimum_length, minimum_width,
                          require_support=True):
    """Re-use a confirmed bay, moving one edge inward around new occupied cells.

    require_support=False is for callers that hold the bay in a drift-free local frame and
    release it by other rules (the hand-push survey): the boundary structures may fade from
    the SLAM map once the rig has passed them.
    """
    if reference is None or observation.target is not None or observation.narrow:
        return None
    bay = reference.target
    if (observation.lidar_target is not None
            and not same_bay(observation.lidar_target, bay, center_limit=.25, length_limit=.45)):
        return None
    if require_support and not pair_still_observed(grid, reference.components):
        return None
    return inset_free_bay(grid, bay, minimum_length, minimum_width)


def split_wall(local, points, config, resolution):
    """Split structures off a long occupied run (a wall) by how far they stick out.

    local/points: road-frame and world coordinates of one connected component longer
    than max_structure_extent_m. Per longitudinal bin the cell nearest the road is kept;
    a line fitted to the wall-level bins is the wall face, and runs of bins nearer than
    structure_protrusion_m are structures. Returns a list of world point arrays.
    """
    u, v = local[:, 0], local[:, 1]
    bins = np.floor((u-u.min())/resolution).astype(int)
    nearest = np.full(bins.max()+1, np.inf)
    np.minimum.at(nearest, bins, v)
    have = np.isfinite(nearest)
    centres = u.min()+(np.arange(len(nearest))+.5)*resolution
    use = have.copy()
    for _ in range(5):
        if use.sum() < 2:
            return []
        slope, intercept = np.polyfit(centres[use], nearest[use], 1)
        line = slope*centres+intercept
        use = have & (nearest >= line-config.structure_protrusion_m)
    if abs(math.atan(slope)) > math.radians(config.max_heading_deg):
        return []
    protruding = np.flatnonzero(have & (nearest < line-config.structure_protrusion_m))
    if not len(protruding):
        return []
    join = max(1, int(math.ceil(config.cluster_join_m/resolution)))
    runs = np.split(protruding, np.flatnonzero(np.diff(protruding) > join+1)+1)
    structures = []
    for run in runs:
        keep = ((bins >= run[0]) & (bins <= run[-1])
                & (v < slope*u+intercept-config.structure_protrusion_m/2))
        if (keep.sum() >= config.min_structure_cells
                and np.max(np.ptp(local[keep], axis=0)) <= config.max_structure_extent_m):
            structures.append(points[keep])
    return structures


def connected_wall_returns(grid, points, along, minimum_length):
    """Use raw connected cells to keep isolated specks from defining a rear wall."""
    cells = grid.world_to_cell(points)
    cells -= cells.min(axis=0)
    mask = np.zeros(tuple(cells.max(axis=0)[::-1]+1), dtype=bool)
    mask[cells[:, 1], cells[:, 0]] = True
    labels, _ = label(mask, structure=np.ones((3, 3), dtype=bool))
    point_labels = labels[cells[:, 1], cells[:, 0]]
    order = np.argsort(point_labels)
    cuts = np.flatnonzero(np.diff(point_labels[order]))+1
    parts = (points[group] for group in np.split(order, cuts))
    return [part for part in parts if np.ptp(part @ along) >= minimum_length]


def observe_two_structure_gap(grid, road_pose, config=PairConfig(), *,
                              camera_evidence=(), require_camera=True, minimum_goal_width=0.,
                              minimum_plan_length=None, camera_sightings=(), camera_aid_tie_break=True, projected_groups=()):
    """Measure left-side facing edges; bay depth from a measured rear wall or configured.

    Heading is the line between the two road-facing structure anchors, bounded
    by the initial road-heading prior. Unknown space is never filled here.
    A minimum plan length selects the hand-push survey: find same-row pairs
    by geometry and show short bays without sending them to the planner.
    """
    camera_sightings = np.asarray(camera_sightings, dtype=float).reshape(-1, 4)
    road_pose = np.asarray(road_pose, dtype=float)
    if road_pose.shape != (3,) or not np.isfinite(road_pose).all():
        raise ValueError('Expected finite initial road pose [x,y,yaw]')
    survey = minimum_plan_length is not None
    # Four connected cells on the 5 cm field map, scaled to other resolutions.
    speck_cells = (max(config.max_speck_cells, int(.01/grid.resolution**2+1e-6))
                   if survey else config.max_speck_cells)
    result = PairObservation(reason='waiting for two observed left-side structures (found 0)')
    ji = np.argwhere(grid.data >= 50)
    if not len(ji):
        return result
    xy = grid.cell_to_world(ji[:, ::-1])
    road = transform(xy-road_pose[:2], [0, 0], -road_pose[2])
    keep = ((road[:, 0] > config.min_longitudinal_m) & (road[:, 0] < config.max_longitudinal_m)
            & (road[:, 1] > config.min_lateral_m) & (road[:, 1] < config.max_lateral_m))
    mask = np.zeros_like(grid.data, dtype=bool)
    selected = ji[keep]
    mask[selected[:, 0], selected[:, 1]] = True
    radius = max(1, int(math.ceil(config.cluster_join_m/(2*grid.resolution))))
    labels, _ = label(binary_dilation(mask, iterations=radius))
    components, walls = [], []

    def add(points):
        local = transform(points-road_pose[:2], [0, 0], -road_pose[2])
        lo, hi = local.min(axis=0), local.max(axis=0)
        anchor = np.array([(lo[0]+hi[0])/2, lo[1]])
        components.append((anchor, points, float(hi[0]-lo[0]), float(hi[1]-lo[1])))

    for k, region in enumerate(find_objects(labels), start=1):
        cells = np.argwhere(mask[region] & (labels[region] == k))
        cells += [axis.start for axis in region]
        if len(cells) < config.min_structure_cells:
            continue
        points = grid.cell_to_world(cells[:, ::-1])
        local = transform(points-road_pose[:2], [0, 0], -road_pose[2])
        if np.max(np.ptp(local, axis=0)) > config.max_structure_extent_m:
            # A wall, possibly with structures standing against it.
            walls.append(points)
            for structure in split_wall(local, points, config, grid.resolution):
                add(structure)
            continue
        add(points)
    components.sort(key=lambda value: value[0][0])
    if survey and config.endpoint_merge_m > 0 and len(components) > 1:
        def extent(points):
            local = transform(points-road_pose[:2], [0, 0], -road_pose[2])
            return local.min(axis=0), local.max(axis=0)

        merged = [components[0]]
        for component in components[1:]:
            lo, hi = extent(component[1])
            plo, phi = extent(merged[-1][1])
            union_lo, union_hi = np.minimum(lo, plo), np.maximum(hi, phi)
            if (lo[0]-phi[0] <= config.endpoint_merge_m and plo[0]-hi[0] <= config.endpoint_merge_m
                    and lo[1] <= phi[1]+grid.resolution and hi[1] >= plo[1]-grid.resolution
                    and np.max(union_hi-union_lo) <= config.max_structure_extent_m):
                points = np.vstack([merged[-1][1], component[1]])
                anchor = np.array([(union_lo[0]+union_hi[0])/2, union_lo[1]])
                merged[-1] = (anchor, points, float(union_hi[0]-union_lo[0]), float(union_hi[1]-union_lo[1]))
            else:
                merged.append(component)
        components = merged
    wall_points = np.vstack(walls) if walls else np.zeros((0, 2))
    result.first_obstacle = bool(components)
    result.walls = tuple(walls)
    result.structures = len(components)
    if len(components) < 2:
        result.components = tuple(c[1] for c in components)
        result.reason = f'waiting for two observed left-side structures (found {len(components)})'
        return result
    valid, narrow_candidates, provisional, rejected = [], [], [], []
    pad = grid.resolution/math.sqrt(2)
    if survey:
        road_along = np.array([math.cos(road_pose[2]), math.sin(road_pose[2])])
        wall_parts = [connected_wall_returns(grid, c[1], road_along, config.min_wall_piece_m)
                      if c[2] >= config.min_wall_piece_m else [] for c in components]
        walls = [part for points in walls
                 for part in connected_wall_returns(grid, points, road_along, config.min_wall_piece_m)]
        wall_points = np.vstack(walls) if walls else np.zeros((0, 2))
        result.walls = tuple(walls)
    # Survey endpoint shapes can be partial returns. Keep rear wall pieces for
    # depth estimation, but compare endpoints on the roadside row.
    endpoints = [i for i, (anchor, points, length, depth) in enumerate(components)
                 if not survey or (anchor[0] > 0 and .8 <= anchor[1] <= 2.
                                   and .22 <= length <= 1.30 and .18 <= depth <= .80
                                   and len(points)*grid.resolution**2 >= .03-1e-8)]
    for position, i in enumerate(endpoints):
        a, first, _, _ = components[i]
        stop = len(endpoints) if survey else position+5
        for j in endpoints[position+1:stop]:
            b, second, _, _ = components[j]
            if survey:
                # Same-row endpoints must have similar distance from the road.
                # Check occupancy in the actual proposed bay below.
                if abs(a[1]-b[1]) > .30:
                    continue
            else:
                between = [c[0][1] for c in components[i+1:j]]
                if between and min(between) < max(a[1], b[1])+config.structure_protrusion_m:
                    break
            angle = math.atan2(b[1]-a[1], b[0]-a[0])
            if abs(angle) > math.radians(config.max_heading_deg):
                rejected.append((None, f'pair heading {math.degrees(angle):.1f} deg > {config.max_heading_deg:.1f}'))
                continue
            heading = road_pose[2]+angle
            one = transform(first-road_pose[:2], [0, 0], -heading)
            two = transform(second-road_pose[:2], [0, 0], -heading)
            start, end = float(one[:, 0].max()+pad), float(two[:, 0].min()-pad)
            length = end-start
            if not config.min_gap_length <= length <= config.max_gap_length:
                rejected.append((length, f'gap {length:.2f} m outside {config.min_gap_length:.2f}..'
                                         f'{config.max_gap_length:.2f} m'))
                continue
            below_plan_length = survey and length < minimum_plan_length
            camera = bool(camera_evidence) and camera_confirms_pair(
                (first, second), camera_evidence, config.camera_match_distance_m)
            projected = bool(projected_groups) and camera_confirms_pair(
                (first, second), projected_groups, config.camera_match_distance_m)
            aid = len(camera_sightings) > 0 and all(camera_sees_structure(points, camera_sightings)
                                                 for points in (first, second))
            entrance = float((one[:, 1].min()+two[:, 1].min())/2-pad)
            # Nearest wall cell behind the entrance inside the gap span is the rear boundary;
            # the bay's inner edge sits on it when within slot_width.
            pieces = ([part for group in wall_parts[i+1:j] for part in group] if survey else
                      [c[1] for c in components[i+1:j] if c[2] >= config.min_wall_piece_m])
            rear_points = np.vstack([wall_points, *pieces])
            depth = None
            if len(rear_points):
                rear = transform(rear_points-road_pose[:2], [0, 0], -heading)
                behind = ((rear[:, 0] > start+pad) & (rear[:, 0] < end-pad)
                          & (rear[:, 1] > entrance+pad) & (rear[:, 1] < entrance+config.slot_width+pad))
                if behind.any():
                    depth = float(rear[behind, 1].min()-pad-entrance)
            inner = entrance+depth if depth is not None else entrance+config.slot_width
            # Keep the rear boundary fixed. A shallow setup may place part of
            # the parked rig on the road side of the two structures.
            goal_width = max(config.slot_width, minimum_goal_width)
            center = transform([[(start+end)/2, inner-goal_width/2]], road_pose[:2], heading)[0]
            target = PairTarget(center, heading, length, goal_width,
                            'two LiDAR structures; inner edge on measured rear wall' if depth is not None
                            else 'two LiDAR structures; fixed lateral depth; no rear wall within depth')
            free, fraction, unknown, blob = observed_interior(
                grid, target, config.interior_margin_m, config.max_unknown_fraction, speck_cells)
            occupied_fraction = max(0., 1.-fraction-unknown)
            dense_specks = survey and occupied_fraction > .02+1e-9
            free = free and not dense_specks
            target.depth_observed = free
            clear_of_obstacles = blob is not None and blob <= speck_cells and not dense_specks
            eligible = clear_of_obstacles and (camera or not require_camera)
            narrow = eligible and free and below_plan_length
            if blob is None:
                reason = 'bay interior outside usable detection grid'
            elif dense_specks:
                reason = f'gap found; occupied cells comprise {occupied_fraction:.1%} of bay interior (maximum 2%)'
            elif not clear_of_obstacles:
                reason = (f'gap found; interior blocked or unknown (free={fraction:.3f}, '
                          f'unknown={unknown:.3f}/{config.max_unknown_fraction:.3f}, '
                          f'occupied_group_cells={blob}/{speck_cells})')
            elif require_camera and not camera:
                reason = 'waiting for calibrated camera confirmation of both LiDAR structures'
            elif below_plan_length:
                reason = f'gap {length:.2f} m below planning minimum {minimum_plan_length:.2f} m'
            elif not free:
                reason = 'pair confirmed; depth unobserved; verify parking path on measured grid'
            elif camera:
                reason = 'two structures and observed free interior confirmed'
            elif survey:
                reason = 'LiDAR roadside pair and observed free interior confirmed'
                if aid:
                    reason += '; camera aid saw cars at both structures'
            else:
                reason = 'LiDAR-only test: camera confirmation bypassed'
            observation = PairObservation(
                first_obstacle=True, gap_seen=True, second_obstacle=True,
                target=target if eligible and not below_plan_length else None,
                obstacle_intervals=((float(one[:, 0].min()-pad), start),
                                    (end, float(two[:, 0].max()+pad))),
                lidar_target=target, components=(first, second), free_fraction=fraction,
                camera_confirmed=camera, camera_aid=aid, projected_pair=projected, rear_wall=depth is not None, rear_depth_m=depth,
                walls=tuple(walls), structures=len(components),
                reason=reason, narrow=narrow,
                # Give an established survey candidate time to recover from a small return.
                # This flag never makes an occupied candidate eligible for planning.
                interior_recheck=(survey and blob is not None and speck_cells < blob
                                  and blob*grid.resolution**2 <= .03+1e-8
                                  and not dense_specks and unknown <= config.max_unknown_fraction
                                  and not below_plan_length and (camera or not require_camera)))
            if observation.target is not None:
                valid.append(observation)
            elif narrow:
                narrow_candidates.append(observation)
            else:
                provisional.append(observation)
    choices = ((valid+narrow_candidates) if survey else (valid or narrow_candidates)) or provisional
    if choices:
        def distance(observation):
            return float(np.linalg.norm(observation.lidar_target.center-road_pose[:2]))

        result = min(choices, key=lambda obs: (not obs.lidar_target.depth_observed, distance(obs)))
        if survey:
            # Camera evidence breaks ties between nearby, equally observed bays.
            # camera_aid_tie_break is off once auto parking holds a bay, so later sightings cannot
            # switch the choice away from it.
            supported = [obs for obs in choices
                         if (obs.camera_confirmed or (camera_aid_tie_break and
                             (obs.camera_aid or (obs.projected_pair and obs.target is not None))))
                         and obs.lidar_target.depth_observed == result.lidar_target.depth_observed
                         and distance(obs) <= distance(result)+.35]
            if supported:
                # Estimated groups can only promote a LiDAR-approved, plannable opening.
                result = min(supported, key=lambda obs: (
                    not obs.camera_confirmed,
                    not (camera_aid_tie_break and obs.projected_pair and obs.target is not None),
                    distance(obs)))
    else:
        result.components = tuple(c[1] for c in components)
        result.reason = (f'{len(components)} structures found but no usable pair: '
                         + ('; '.join(r for _, r in rejected[:3]) or 'an object in front sits between them'))
    result.rejected_pairs = tuple(rejected)
    return result
