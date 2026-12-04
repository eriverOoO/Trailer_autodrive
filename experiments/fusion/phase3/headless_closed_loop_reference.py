"""(Reference written during the system analysis; the experiment uses phase3/closed_loop.py.)
Headless closed loop on the EXISTING real_parking stack (no ROS graph, no Gazebo).

grid + road pose -> observe_two_structure_gap -> open_bay_unknown/block_behind_bay
-> goal candidates (TwoStructureParkingTest legacy policy) -> HybridAStar.parking_plan
-> Controller + ArticulationSafety + RK4 step() -> collision / PARKED predicate.
"""
import math, sys, time, json, argparse
from pathlib import Path
import numpy as np

W = Path(__file__).resolve().parents[3] / 'mvsim_slam_real'
from real_parking.bootstrap import install_b
mod = install_b()                       # Final B planner patches (native clearance, shot, resume20, steering priority)
from real_parking.two_structure_gap import PairConfig, observe_two_structure_gap
from real_parking.two_structure_test import block_behind_bay, open_bay_unknown   # imports rclpy (only module import)
from real_vehicle_bridge.geometry import VehicleGeometry
from tractor_trailer_model import Footprints, step, transform, wrap
from tractor_parking_perception import planning_grid
from tractor_parking_clearance import path_metrics, PLANNER_HARD_CLEARANCE_M
from tractor_parking_controller import Controller
import tractor_parking_controller as ctl_mod
from tractor_parking_articulation_safety import ArticulationSafety

RES = .05


class SimClock:
    t = 0.
    @classmethod
    def monotonic(cls):
        return cls.t


def scene(gap, wall=False):
    """Same synthetic layout as tests/test_two_structure_rear_block.py::scene."""
    origin = np.array([-4., -3., 0.])
    data = np.zeros((160, 400), dtype=np.int16)
    rows, cols = np.indices(data.shape)
    xy = transform(np.c_[(cols.ravel()+.5)*RES, (rows.ravel()+.5)*RES], origin[:2], origin[2]).reshape(*data.shape, 2)
    x, y = xy[..., 0], xy[..., 1]
    for start in (2., 2.99+gap):
        data[(x >= start) & (x <= start+.99) & (y >= 1.) & (y <= 1.55)] = 100
    if wall:
        data[(x >= -3.) & (x <= 15.) & (y > 1.55) & (y <= 1.70)] = 100
    return data, origin, np.array([0., 0., 0.])


def run(gap=3.6, timeout=90., quantize=False, require_camera=True):
    vehicle = VehicleGeometry(W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml')
    geometry = vehicle.model()
    footprints = Footprints(*vehicle.polygons(), geometry)
    data, origin, road = scene(gap)

    # 1) Bay detection (same config tweak as TwoStructureParkingTest.detect_gap)
    config = PairConfig(slot_width=1.10, min_gap_length=max(2.6, float(footprints.size[0])+.36))
    detect_grid = planning_grid(data, RES, origin, simulation_clearance=True)
    lidar_only = observe_two_structure_gap(detect_grid, road, config, require_camera=False,
                                           minimum_goal_width=float(footprints.size[1])+.36)
    # Simulated camera evidence: one point set per structure (here: the LiDAR components themselves)
    evidence = [np.asarray(c) for c in lidar_only.components] if require_camera else ()
    t0 = time.monotonic()
    obs = observe_two_structure_gap(detect_grid, road, config, camera_evidence=evidence,
                                    require_camera=require_camera,
                                    minimum_goal_width=float(footprints.size[1])+.36)
    detect_s = time.monotonic()-t0
    assert obs.target is not None, obs.reason
    target = obs.target

    # 2) Planning grid exactly as TwoStructureParkingTest.grid(): open bay unknown, virtual rear wall
    pdata = open_bay_unknown(data, RES, origin, target) if target.depth_observed else data
    pdata = block_behind_bay(pdata, RES, origin, target, 0.0)
    grid = planning_grid(pdata, RES, origin, simulation_clearance=True)
    raw = planning_grid(data, RES, origin, simulation_clearance=True)

    # 3) Start pose after the forward search passed the bay; goal candidates (legacy two-structure policy)
    start = np.array([2.99+gap+.99+1., 0., 0., 0.])
    heading = target.heading
    along = np.array([math.cos(heading), math.sin(heading)]); normal = np.array([-along[1], along[0]])
    offsets = ((.4, 0.), (.4, .1), (0., 0.), (.2, 0.), (.4, -.1), (.6, 0.))
    path = goal = None; errors = []; t0 = time.monotonic()
    for shift, lateral in offsets:
        g = footprints.goal(target.center-shift*along+lateral*normal, heading)
        if not target.contains(footprints.world(g)) or not grid.check(g, footprints):
            continue
        road_y = float((start[:2]-g[:2])@normal)
        # staging distances as TwoStructureParkingTest.staging_distances (legacy)
        past = float((target.center-g[:2])@along)+target.length/2
        ahead = max(float((start[:2]-g[:2])@along), past)
        dists = []
        for d in dict.fromkeys((ahead, ahead+.5, ahead+1., ahead-.5, 7.)):
            if d < past: continue
            e = g.copy(); e[:2] += d*along+road_y*normal
            if grid.check(e, footprints): dists.append(d)
        if not dists: continue
        try:
            path = mod.HybridAStar(geometry, footprints, grid, timeout=timeout).parking_plan(
                start, g, road_y=road_y, staging_distances=tuple(dists))
            goal = g; break
        except RuntimeError as exc:
            errors.append(str(exc))
    plan_s = time.monotonic()-t0
    if path is None:
        return dict(planned=False, errors=errors, plan_s=plan_s)
    metrics = path_metrics(raw, path.states, footprints)

    # 4) Closed loop with the existing controller + reverse articulation guard + kinematic model
    ctl_mod.time = SimClock          # Controller uses time.monotonic() for its 1 s gear-change hold
    SimClock.t = 0.
    ctrl = Controller(path, geometry, speed_factor=1.755, completion_hinge_deg=6.25)
    guard = ArticulationSafety(geometry)
    s = start.copy(); dt = .1; collided = False; done = False; trace = []
    for k in range(6000):
        SimClock.t = k*dt
        v, delta, done = ctrl.command(s, dt)
        v, delta, info = guard.project(s, v, delta, SimClock.t, SimClock.t)
        ctrl.last_delta = delta
        guard.record(SimClock.t, v, delta)
        if done: break
        if info['stop']: break
        d_exec = (round(delta/geometry.max_steer*7)*geometry.max_steer/7) if quantize else delta
        s = step(s, v, d_exec, dt, geometry)
        trace.append(s.copy())
        if not raw.collision_free(s, footprints) or abs(wrap(s[3]-s[2])) >= math.radians(35):
            collided = True; break
    err = s-goal; err[2:] = wrap(err[2:])
    parked = (np.linalg.norm(err[:2]) < .20 and max(abs(err[2:])) < math.radians(5)
              and abs(wrap(s[3]-s[2])) < math.radians(6.25) and not collided
              and target.contains(footprints.world(s)))
    return dict(planned=True, detect_s=round(detect_s, 4), plan_s=round(plan_s, 2),
                planner_elapsed_s=round(path.elapsed, 2), expanded=path.expanded,
                path_len_m=round(path.length, 2), gear_changes=path.gear_changes,
                raw_path_valid=bool(metrics['valid']), raw_min_clearance_m=round(metrics['minimum_clearance_m'], 3),
                target=dict(center=np.round(target.center, 3).tolist(), heading=target.heading,
                            length=round(target.length, 3), width=target.width,
                            camera_confirmed=obs.camera_confirmed, reason=obs.reason),
                sim_steps=len(trace), sim_time_s=round(len(trace)*dt, 1), controller_done=bool(done),
                collided=collided, pos_err_m=round(float(np.linalg.norm(err[:2])), 3),
                heading_err_deg=np.round(np.degrees(err[2:]), 2).tolist(),
                final_phi_deg=round(math.degrees(wrap(s[3]-s[2])), 2), parked=bool(parked))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--gap', type=float, default=3.6)
    p.add_argument('--timeout', type=float, default=90.)
    p.add_argument('--quantize', action='store_true')
    p.add_argument('--lidar-only', action='store_true')
    a = p.parse_args()
    print(json.dumps(run(a.gap, a.timeout, a.quantize, not a.lidar_only), indent=1))
