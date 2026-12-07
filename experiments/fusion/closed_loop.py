"""Numerical parking pilot using the project's planner/controller and observed map guards.

Simulator state is internal to the plant and sensors. Scoring gets it only
after the run. No ROS publishers or hardware interfaces are created.
"""
import argparse
import csv
import math
from pathlib import Path
import sys
import time
import select
import shlex
import subprocess
import tempfile

import cv2
import numpy as np

from perception import Layers, calibration, point_shape, update_pose
from scene import CONFIG, GEOMETRY, LIDAR, ORIGIN, RES, observe, world

sys.path.insert(0, str(CONFIG.parents[1]/'real_vehicle_bridge'))
from real_vehicle_bridge.geometry import VehicleGeometry
from real_parking.bootstrap import install_b
from real_parking.two_structure_test import block_behind_bay
from tractor_parking_articulation_safety import ArticulationSafety
from tractor_parking_clearance import SimulationParkingGrid
from tractor_parking_controller import Controller
from tractor_parking_perception import Target
from tractor_trailer_model import Footprints, derivative, step, wrap

DT = .20


def physical_score(history, boxes, bay, footprints):
    """Evaluator only: test each simulated state against analytic object polygons."""
    minimum = np.inf
    collision = False
    for state in history:
        polygons = footprints.world(state)
        for body in polygons:
            body = body.astype(np.float32)
            for a, b, _, d, e, _, _ in boxes:
                rect = np.array([[a,b], [d,b], [d,e], [a,e]], np.float32)
                if np.any(rect.min(0) > body.max(0)+minimum) or np.any(body.min(0) > rect.max(0)+minimum):
                    continue
                if cv2.intersectConvexConvex(body, rect)[0] > 0:
                    collision, minimum = True, 0.
                    continue
                distance = min(abs(cv2.pointPolygonTest(other, tuple(map(float, p)), True))
                               for poly, other in ((body, rect), (rect, body)) for p in poly)
                minimum = min(distance, minimum)
    x0, x1, y0, y1 = bay
    target = Target(np.array([(x0+x1)/2, (y0+y1)/2]), 0., x1-x0, y1-y0)
    final = history[-1]
    parked = (target.contains(footprints.world(final)) and np.max(abs(wrap(final[2:]))) <= math.radians(5)
              and abs(wrap(final[3]-final[2])) <= math.radians(6.25))
    return collision, minimum, parked


class Plant:
    def __init__(self, objects, state, geometry, seed):
        self.objects, self.state, self.geometry = objects, state.copy(), geometry
        self.random = np.random.default_rng(seed)

    def advance(self, v, steering):
        mid = self.state + derivative(self.state, v, steering, self.geometry)*DT/2
        gyro = derivative(mid, v, steering, self.geometry)[2:] + self.random.normal(0, .0004, 2)
        encoder = v*DT*(1+self.random.normal(.004, .004))
        self.state = step(self.state, v, steering, DT, self.geometry)
        return encoder, gyro

    def sensors(self, arm, seed):
        rgb, ranges, _, _ = observe(self.objects, self.state, 1., seed)
        return rgb, ranges[int(arm == 'E')]


class LivePredictor:
    def __init__(self, command):
        self.process = subprocess.Popen(shlex.split(command), stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, text=True, bufsize=1)

    def predict(self, image):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            np.save(path/'rgb.npy', image)
            self.process.stdin.write(folder+'\n')
            self.process.stdin.flush()
            if not select.select([self.process.stdout], [], [], 30)[0]:
                raise TimeoutError('learned geometry worker timed out')
            if self.process.stdout.readline().strip() != 'ok':
                raise RuntimeError('learned geometry worker failed')
            return point_shape(np.load(path/'points.npy'))

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()


def grid_for(data, ai, target):
    merged = data.copy()
    merged[ai] = 100
    clipped = block_behind_bay(merged, RES, (*ORIGIN, 0.), target)
    return SimulationParkingGrid(clipped, RES, (*ORIGIN, 0.), unknown_occupied=True)


def simulate(data, arm, plant, footprints, budget, predictor):
    pose = data['pose'][-1].copy()
    trajectory = [plant.state.copy()]
    estimates = [pose.copy()]
    if not len(data['target']):
        return 'no_stable_bay', False, trajectory, estimates, None
    # Online learned inference must follow diverging trajectories. The pilot
    # does not replay old image predictions for a new vehicle pose.
    if arm in 'CD' and predictor is None:
        return 'online_learned_refresh_unverified', False, trajectory, estimates, None
    tx, ty, heading, length, width = data['target']
    target = Target(np.array([tx, ty]), heading, length, width)
    raw = data['lidar_map']
    grid = grid_for(raw, data['ai_layer'], target)
    along = np.array([math.cos(heading), math.sin(heading)])
    goals = [footprints.goal(target.center-shift*along, heading) for shift in (.4, 0., .2, .6)]
    goals = [p for p in goals if target.contains(footprints.world(p)) and grid.check(p, footprints)]
    if not goals or not grid.check(pose, footprints):
        return 'observed_grid_start_or_goal_unsafe', False, trajectory, estimates, None
    module = install_b()
    started = time.perf_counter()
    try:
        path = module.HybridAStar(plant.geometry, footprints, grid, timeout=budget).plan(pose, goals[0], (1, -1))
    except RuntimeError as exc:
        return 'planning_failed: '+str(exc), False, trajectory, estimates, time.perf_counter()-started
    seconds = time.perf_counter()-started
    if not grid.path_free(path.states, footprints):
        return 'path_hard_clearance_guard', False, trajectory, estimates, seconds
    controller = Controller(path, plant.geometry, speed_factor=1.755)
    safety = ArticulationSafety(plant.geometry)
    layer = Layers(.30 if arm == 'E' else LIDAR[2], False, seen=raw >= 0, hits=raw >= 50)
    layer.votes[data['ai_layer']] = 2
    for i in range(2500):
        if i % 3 == 0:
            image, scan = plant.sensors(arm, i+32768)
            if not np.isfinite(scan).any():
                return 'missing_measured_returns', False, trajectory, estimates, seconds
            inferred = None
            if predictor is not None:
                try:
                    inferred = predictor.predict(image)
                    if arm == 'C':
                        try:
                            scale, shift, _, _ = calibration(scan, inferred)
                            inferred = inferred*scale+shift
                        except ValueError:
                            inferred = None
                except (OSError, RuntimeError, ValueError) as err:
                    return 'geometry_stream_guard: '+str(err), False, trajectory, estimates, seconds
            layer.integrate(pose, scan, inferred=inferred)
            grid = grid_for(*layer.arrays(), target)
            tail = path.states[controller.index:]
            if not grid.path_free(np.vstack([pose, tail]), footprints):
                return 'updated_map_path_guard', False, trajectory, estimates, seconds
        cmd_v, cmd_delta, done = controller.command(pose, DT)
        if done:
            return 'controller_completed', True, trajectory, estimates, seconds
        # Controller gear-change hold uses wall time. In this fast simulation
        # consume the same one second in simulated time with zero motion.
        if controller.hold_until > time.monotonic():
            controller.hold_until = 0.
            for _ in range(round(1/DT)):
                encoder, gyro = plant.advance(0., 0.)
                pose = update_pose(pose, encoder, gyro, DT)
                trajectory.append(plant.state.copy())
                estimates.append(pose.copy())
            continue
        now = i*DT
        cmd_v, cmd_delta, guard = safety.project(pose, cmd_v, cmd_delta, now, now, DT)
        if guard['stop'] or abs(wrap(pose[3]-pose[2])) >= math.radians(35):
            return 'articulation_guard', False, trajectory, estimates, seconds
        predicted = [step(pose, cmd_v, cmd_delta, d, plant.geometry) for d in np.arange(.1, 1.51, .1)]
        if not grid.path_free(np.array(predicted), footprints):
            return 'runtime_swept_clearance_guard', False, trajectory, estimates, seconds
        safety.record(now, cmd_v, cmd_delta)
        encoder, gyro = plant.advance(cmd_v, cmd_delta)
        pose = update_pose(pose, encoder, gyro, DT)
        trajectory.append(plant.state.copy())
        estimates.append(pose.copy())
    return 'controller_timeout', False, trajectory, estimates, seconds


def run(dataset, results, budget, workers, scenarios):
    vehicle = VehicleGeometry(str(CONFIG/'vehicle_geometry.yaml'))
    geometry = vehicle.model()
    footprints = Footprints(*vehicle.polygons(), geometry)
    out = results/'closed_loop.csv'
    fields = ('scenario seed arm status moved controller_completed parking_success collision '
              'minimum_clearance_m plan_seconds reason').split()
    with out.open('w', newline='') as f:
        writer = csv.DictWriter(f, fields, lineterminator='\n')
        writer.writeheader()
        for sensor in sorted((dataset/'sensors').glob('*.npz')):
            scene, seed = sensor.stem.rsplit('_', 1)
            if scenarios and scene not in scenarios:
                continue
            seed = int(seed)
            objects, _ = world(scene, np.random.default_rng(seed))
            # End of the shared straight survey. Plant-only initial condition.
            plant_initial = np.array([8.35, 0., 0., 0.])
            for arm in 'ABCDE':
                params = dict(scenario=scene, seed=seed, arm=arm)
                source = results/'layers'/f'{sensor.stem}_{arm}.npz'
                if not source.exists():
                    writer.writerow(dict(**params, status='unverified', reason='missing offline run'))
                    continue
                plant = Plant(objects, plant_initial, geometry, seed)
                with np.load(source) as raw:
                    reason, done, history, estimate, seconds = simulate(dict(raw), arm, plant, footprints, budget, workers.get(arm))
                if 'unverified' in reason:
                    writer.writerow(dict(**params, status='unverified', reason=reason))
                    continue
                # Only now open ground truth, for independent eval.
                with np.load(dataset/'truth'/sensor.name) as raw:
                    collision, clearance, parked = physical_score(history, raw['boxes'], raw['bay'], footprints)
                moved = bool(np.linalg.norm(np.asarray(history)[:, :2]-history[0][:2], axis=1).max() > .005)
                writer.writerow(dict(**params, status='executed', moved=int(moved),
                                     controller_completed=int(done), parking_success=int(done and parked and not collision),
                                     collision=int(collision), minimum_clearance_m=clearance,
                                     plan_seconds=seconds, reason=reason))
                if len(history) > 1:
                    np.savez_compressed(results/'layers'/f'{sensor.stem}_{arm}_closed.npz',
                                        simulation_pose=history, estimated_pose=estimate)
                f.flush()
                print(scene, seed, arm, reason, flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset', type=Path)
    p.add_argument('results', type=Path)
    p.add_argument('--planner-timeout', type=float, default=4.)
    p.add_argument('--scenarios', nargs='+')
    p.add_argument('--moge-worker', help='Persistent RGB → MoGe-2 worker command')
    p.add_argument('--pointdit-worker', help='Persistent RGB → raw PointDiT point map command')
    a = p.parse_args()
    workers = {}
    try:
        for arm, command in [('C', a.pointdit_worker), ('D', a.moge_worker)]:
            if command:
                workers[arm] = LivePredictor(command)
        run(a.dataset, a.results, a.planner_timeout, workers, a.scenarios)
    finally:
        for worker in workers.values():
            worker.close()
