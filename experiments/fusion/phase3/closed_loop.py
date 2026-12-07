"""Phase 3: park with the EXISTING planner/controller on each arm's own map; judge against truth.

Pipeline per (run, arm), adapted from phase3/headless_closed_loop_reference.py (system analysis):
  arm map + target (from phase2/arms.py)
  -> open_bay_unknown / block_behind_bay (two_structure_test.py, unchanged)
  -> goal candidates, legacy two-structure offsets
  -> install_b() HybridAStar.parking_plan (unchanged, incl. its collision checks on the ARM map)
  -> Controller + ArticulationSafety + RK4 kinematic step (unchanged)
Truth is used only to judge: collision of the executed footprints with the TRUE obstacle
occupancy (expressed in the arm's map frame at the end of the survey), true minimum clearance,
and whether both bodies end inside the TRUE bay.

Scope/limits (stated in the report): the map is frozen after the survey (no re-perception during
the manoeuvre), localisation during the manoeuvre is exact relative to that map, actuation is
the kinematic model (no PWM/slip). Perception differences therefore act through the map/target.

Run with system python3 + ROS Humble (numpy<2, rclpy importable):
  source /opt/ros/humble/setup.bash
  export AMENT_PREFIX_PATH=<repo>/mvsim_slam_real/install/real_parking:$AMENT_PREFIX_PATH
  python3 phase3/closed_loop.py runs/phase2/tall_101/arm_A_thr0.65.npz
"""
from pathlib import Path
import argparse
import json
import math
import sys
import time

import numpy as np

REPO = Path(__file__).resolve().parents[3] / 'mvsim_slam_real'
for p in ('src/real_parking', 'src/real_parking/real_parking/vendor', 'src/real_vehicle_bridge'):
    sys.path.insert(0, str(REPO / p))

from real_parking.bootstrap import install_b  # noqa: E402
MOD = install_b()
from real_parking.two_structure_gap import PairTarget  # noqa: E402
from real_parking.two_structure_test import block_behind_bay, open_bay_unknown  # noqa: E402
from real_vehicle_bridge.geometry import VehicleGeometry  # noqa: E402
from tractor_trailer_model import Footprints, step, wrap  # noqa: E402
from tractor_parking_perception import planning_grid  # noqa: E402
from tractor_parking_clearance import path_metrics  # noqa: E402
import tractor_parking_controller as ctl_mod  # noqa: E402
from tractor_parking_controller import Controller  # noqa: E402
from tractor_parking_articulation_safety import ArticulationSafety  # noqa: E402


class SimClock:
    t = 0.

    @classmethod
    def monotonic(cls):
        return cls.t


def inside(poly, pts):
    """Points inside a convex polygon (counter-clockwise or clockwise)."""
    poly = np.asarray(poly)
    sgn = []
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        sgn.append(np.cross(b - a, np.asarray(pts) - a))
    sgn = np.array(sgn)
    return np.all(sgn >= -1e-9, 0) | np.all(sgn <= 1e-9, 0)


def run(arm_file, timeout):
    d = np.load(arm_file)
    out = dict(file=str(arm_file))
    if not len(d['target']):
        out.update(outcome='no_bay', planned=False, collided=False, parked=False)
        return out
    vehicle = VehicleGeometry(REPO / 'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml')
    geometry = vehicle.model()
    footprints = Footprints(*vehicle.polygons(), geometry)
    data = d['grid'].astype(np.int16)
    res, origin = float(d['res']), np.asarray(d['origin'], float)
    c = d['target']
    target = PairTarget(center=c[:2], heading=float(c[2]), length=float(c[3]), width=float(c[4]),
                        confidence='phase2', depth_observed=bool(c[5]))
    pdata = open_bay_unknown(data, res, origin, target) if target.depth_observed else data
    pdata = block_behind_bay(pdata, res, origin, target, 0.0)
    grid = planning_grid(pdata, res, origin, simulation_clearance=True)
    raw = planning_grid(data, res, origin, simulation_clearance=True)
    truth = planning_grid(np.where(d['gt_occ'], 100, 0).astype(np.int16), res, origin, simulation_clearance=True)

    pose = d['final_pose']
    axle = vehicle.tractor_axle(pose[:2], pose[2])
    start = np.r_[axle, pose[2], pose[2]]
    heading = target.heading
    along = np.array([math.cos(heading), math.sin(heading)])
    normal = np.array([-along[1], along[0]])
    path = goal = None
    errors = []
    t0 = time.monotonic()
    for shift, lateral in ((.4, 0.), (.4, .1), (0., 0.), (.2, 0.), (.4, -.1), (.6, 0.)):
        g = footprints.goal(target.center - shift * along + lateral * normal, heading)
        if not target.contains(footprints.world(g)) or not grid.check(g, footprints):
            continue
        road_y = float((start[:2] - g[:2]) @ normal)
        past = float((target.center - g[:2]) @ along) + target.length / 2
        ahead = max(float((start[:2] - g[:2]) @ along), past)
        dists = []
        for dd in dict.fromkeys((ahead, ahead + .5, ahead + 1., ahead - .5, 7.)):
            if dd < past:
                continue
            e = g.copy()
            e[:2] += dd * along + road_y * normal
            if grid.check(e, footprints):
                dists.append(dd)
        if not dists:
            continue
        try:
            path = MOD.HybridAStar(geometry, footprints, grid, timeout=timeout).parking_plan(
                start, g, road_y=road_y, staging_distances=tuple(dists))
            goal = g
            break
        except RuntimeError as exc:
            errors.append(str(exc)[:160])
    out['plan_s'] = round(time.monotonic() - t0, 2)
    if path is None:
        out.update(outcome='no_path', planned=False, collided=False, parked=False, errors=errors[:3])
        return out
    plan_metrics = path_metrics(raw, path.states, footprints)

    ctl_mod.time = SimClock
    SimClock.t = 0.
    ctrl = Controller(path, geometry, speed_factor=1.755, completion_hinge_deg=6.25)
    guard = ArticulationSafety(geometry)
    s, dt = start.copy(), .1
    trace, collided, stopped, done = [s.copy()], False, False, False
    for k in range(6000):
        SimClock.t = k * dt
        v, delta, done = ctrl.command(s, dt)
        v, delta, info = guard.project(s, v, delta, SimClock.t, SimClock.t)
        ctrl.last_delta = delta
        guard.record(SimClock.t, v, delta)
        if done:
            break
        if info['stop']:
            stopped = True
            break
        s = step(s, v, delta, dt, geometry)
        trace.append(s.copy())
        if not truth.collision_free(s, footprints):
            collided = True
            break
        if abs(wrap(s[3] - s[2])) >= math.radians(35):
            stopped = True
            break
    trace = np.asarray(trace)
    true_metrics = path_metrics(truth, trace, footprints)
    err = s - goal
    err[2:] = wrap(err[2:])
    bodies = footprints.world(s)
    in_true_bay = bool(all(inside(d['gt_bay'], b).all() for b in bodies))
    parked_vs_goal = bool(np.linalg.norm(err[:2]) < .20 and max(abs(err[2:])) < math.radians(5)
                          and abs(wrap(s[3] - s[2])) < math.radians(6.25))
    success = parked_vs_goal and not collided and in_true_bay
    out.update(planned=True, planner_s=round(path.elapsed, 2), path_len_m=round(path.length, 2),
               gear_changes=path.gear_changes, plan_min_clearance_on_arm_map_m=round(plan_metrics['minimum_clearance_m'], 3),
               true_min_clearance_m=round(float(true_metrics['minimum_clearance_m']), 3),
               collided=collided, safety_stop=stopped, controller_done=bool(done), sim_time_s=round(len(trace) * dt, 1),
               pos_err_m=round(float(np.linalg.norm(err[:2])), 3), final_phi_deg=round(math.degrees(wrap(s[3] - s[2])), 2),
               in_true_bay=in_true_bay, parked=bool(success),
               outcome='parked' if success else 'collision' if collided else 'outside_true_bay' if parked_vs_goal else 'not_completed')
    np.save(Path(arm_file).with_suffix('.trace.npy'), trace)
    return out


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('arm_files', nargs='+', type=Path)
    p.add_argument('--timeout', type=float, default=90.)
    a = p.parse_args()
    for f in a.arm_files:
        try:
            r = run(f, a.timeout)
        except Exception as exc:  # report, never hide
            r = dict(file=str(f), outcome='error', error=repr(exc)[:300])
        print(json.dumps(r), flush=True)
