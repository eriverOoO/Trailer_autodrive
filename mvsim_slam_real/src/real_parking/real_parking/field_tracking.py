"""Actuator-aware path refinement and tracking for the instrumented field rig."""
import math
import time

import numpy as np
from scipy.optimize import least_squares

from tractor_parking_controller import Controller
from tractor_trailer_hybrid_astar import Path
from tractor_trailer_model import wrap


def refine_field_path(path, geometry, speed, rate, initial_steering):
    """Regenerate the reference from its exact start under the field steering slew."""
    from native import steering_rollout

    arc = np.r_[0., np.linalg.norm(np.diff(path.states[:, :2], axis=0), axis=1).cumsum()]
    incoming = np.asarray(path.gears[1:], dtype=int)
    if len(incoming) == 0 or arc[-1] <= 1e-6:
        raise RuntimeError('empty field parking maneuver')
    corners = np.r_[0, np.flatnonzero(np.diff(incoming))+1, len(incoming)]
    unwrapped = path.states.copy()
    unwrapped[:, 2:] = np.unwrap(unwrapped[:, 2:], axis=0)
    samples, lengths, gears, controls, nominal = [], [], [], [], []
    for start, end in zip(corners[:-1], corners[1:]):
        span = arc[end]-arc[start]
        if span <= 1e-6:
            continue
        anchors = np.linspace(arc[start], arc[end], 1+max(1, round(span/.23)))
        for left, right in zip(anchors[:-1], anchors[1:]):
            count = max(1, math.ceil((right-left)/.02))
            middle = int(np.clip(np.searchsorted(arc, (left+right)/2), start+1, end))
            controls.extend([len(nominal)]*count)
            nominal.append(path.steering[middle])
            samples.extend(np.linspace(left, right, count+1)[1:])
            lengths.extend([(right-left)/count]*count)
            gears.extend([incoming[start]]*count)
    refs = np.column_stack([np.interp(samples, arc, column) for column in unwrapped.T])
    nominal = np.asarray(nominal)
    gears = np.asarray(gears, dtype=int)
    lengths = np.asarray(lengths)
    controls = np.asarray(controls, dtype=np.int32)
    distances = lengths*gears
    steering_changes = rate*lengths/speed
    initial = unwrapped[0]

    def rollout(commands):
        return steering_rollout(initial, distances, steering_changes, controls, commands,
                                geometry, initial_steering, average_steering=False)

    def errors(commands):
        diff = rollout(commands)-refs[:, None, :]
        shape = (diff*np.array([3., 4., 1.1, 1.3])).transpose(1, 0, 2).reshape(commands.shape[1], -1)
        # Leave heading margin for steering quantization at the parked pose.
        return np.column_stack((shape, diff[-1]*[18., 30., 36., 36.],
                                (commands.T-nominal)*.5)).T

    epsilon = 1e-5
    perturbation = np.eye(len(nominal))*epsilon

    def derivatives(command):
        return (errors(command[:, None]+perturbation)-errors(command[:, None]))/epsilon

    limit = geometry.max_steer
    result = least_squares(lambda command: errors(command[:, None])[:, 0],
                           np.clip(nominal, -limit, limit), jac=derivatives,
                           bounds=(-limit, limit), max_nfev=45, ftol=1e-4)
    states = np.vstack((initial, rollout(result.x[:, None])[:, 0, :]))
    states[:, 2:] = wrap(states[:, 2:])
    targets = result.x[controls]
    return Path(states, np.r_[gears[0], gears], np.r_[targets[0], targets], path.elapsed, path.expanded)


class FieldController(Controller):
    """Track both headings with a constrained, short-horizon model of the field rig."""

    def __init__(self, path, geometry, speed, rate, initial_steering=0.):
        super().__init__(path, geometry)
        self.speed = speed
        self.rate = rate
        self.last_delta = initial_steering
        self.arc = 0.

    def project(self, state, lower, end):
        lo, hi = max(lower, self.index-5), min(end, self.index+15)
        points = self.path.states[lo:hi+1, :2]
        edges = np.diff(points, axis=0)
        if not len(edges):
            return self.cumulative[end]
        offsets = state[:2]-points[:-1]
        fraction = np.clip(np.sum(offsets*edges, axis=1)/np.maximum(1e-12, np.sum(edges**2, axis=1)), 0, 1)
        edge = int(np.argmin(np.sum((offsets-fraction[:, None]*edges)**2, axis=1)))
        i = lo+edge
        return self.cumulative[i]+fraction[edge]*(self.cumulative[i+1]-self.cumulative[i])

    def command(self, state, dt=.1):
        end = self.ends[self.segment]
        lower = self.ends[self.segment-1] if self.segment else 0
        self.arc = max(self.arc, self.project(state, lower, end))
        self.index = min(end, max(lower, int(np.searchsorted(self.cumulative, self.arc, side='right')-1)))
        self.last_reference, _ = self.reference(self.arc, end)
        self.deviation = float(np.linalg.norm(state[:2]-self.last_reference[:2]))
        offset = state[:2]-self.path.states[end, :2]
        tangent = self.path.states[end, :2]-self.path.states[end-1, :2]
        if self.cumulative[end]-self.arc < .025 and (np.linalg.norm(offset) < .035 or offset@tangent >= 0):
            if self.segment+1 == len(self.ends):
                return 0., 0., True
            self.segment += 1
            self.arc = self.cumulative[end]
            self.index = end
            self.hold_until = time.monotonic()+1.
            return 0., 0., False
        if time.monotonic() < self.hold_until:
            return 0., 0., False

        gear = int(self.path.gears[min(end, lower+1)])
        delta = self.predicted_steering(state, end, gear)
        delta = float(np.clip(delta, self.last_delta-self.rate*dt, self.last_delta+self.rate*dt))
        self.last_delta = delta
        self.terms = {'predicted_steering_deg': math.degrees(delta)}
        return gear*self.speed, delta, False

    def predicted_steering(self, state, end, gear):
        from native import steering_rollout

        # Predict 0.84 m with three integration samples per control interval.
        points = np.minimum(self.arc+.035*np.arange(1, 25), self.cumulative[end])
        distances = np.diff(np.r_[self.arc, points])
        if distances[0] <= 1e-9:
            distances[0] = .01
        references, feeds = zip(*(self.reference(value, end) for value in points))
        desired = np.asarray(feeds[::3])
        steps = np.arange(len(distances), dtype=np.int32)
        moving = distances > 1e-9
        # Sample each control interval and the last moving point at the end of a gear.
        sampled = (steps%3 == 2) | ~np.r_[moving[1:], False]
        references = np.asarray(references)[moving & sampled]
        sampled = sampled[moving]
        controls = steps[moving]//3
        distances = distances[moving]
        steering_changes = self.rate*distances/self.speed
        signed_distances = gear*distances

        def errors(commands):
            predicted = steering_rollout(state, signed_distances, steering_changes, controls,
                                         commands, self.geometry, self.last_delta,
                                         average_steering=True)
            diff = predicted[sampled]-references[:, None, :]
            diff[..., 2:] = wrap(diff[..., 2:])
            weighted = (diff*[3., 6., 2., 4.]).transpose(0, 2, 1).reshape(-1, commands.shape[1])
            return np.concatenate((weighted, (commands-desired[:, None])*.13))

        limit = self.geometry.max_steer
        steering = np.clip(desired, -limit, limit)
        scale = np.eye(len(steering))
        for _ in range(4):
            samples = errors(steering[:, None]+np.column_stack((np.zeros(len(steering)), .001*scale)))
            residual = samples[:, 0]
            jacobian = (samples[:, 1:]-samples[:, [0]])/.001
            change = np.linalg.solve(jacobian.T@jacobian+.003*scale, -jacobian.T@residual)
            proposed = np.clip(steering+change, -limit, limit)
            if np.linalg.norm(errors(proposed[:, None])) < np.linalg.norm(residual):
                steering = proposed
            else:
                steering = np.clip(steering+change/3, -limit, limit)
        return steering[0]


def stopping_sweep(state, speed, requested, previous, rate, geometry):
    """Same 400 ms held-command envelope for preflight and live execution."""
    from tractor_trailer_model import step
    sweep = [state]
    applied = previous
    for _ in range(4):
        applied = float(np.clip(requested, applied-rate*.1, applied+rate*.1))
        state = step(state, speed, applied, .1, geometry)
        sweep.append(state)
    return sweep


def preview_field_path(path, geometry, speed, rate, initial_steering, scales,
                       grid, footprints, goal, target, hinge_limit):
    """Dry-run one candidate on a fixed map with perfect pose feedback. No ROS I/O."""
    from real_vehicle_bridge.adapter import AdapterConfig, Conversion
    from tractor_parking_articulation_safety import ArticulationSafety
    from tractor_trailer_model import step

    tracker = FieldController(path, geometry, speed, rate, initial_steering)
    guard = ArticulationSafety(geometry)
    left, right = scales
    adapter = Conversion(AdapterConfig(geometry.wheelbase, geometry.max_steer, rate, speed, speed,
                                       left_steering_full_scale=left, right_steering_full_scale=right))
    adapter.delta = previous = initial_steering
    state = path.states[0].copy()
    minimum = math.inf
    # Include gear changes and bound a controller that fails to make progress.
    for tick in range(math.ceil(1.5*path.length/(speed*.1))+path.gear_changes+20):
        v, delta, done = tracker.command(state)
        if done:
            error = state-goal
            if (np.linalg.norm(error[:2]) >= .10 or np.max(np.abs(wrap(error[2:]))) >= math.radians(5.)
                    or abs(wrap(state[2]-state[3])) >= hinge_limit
                    or not target.contains(footprints.world(state))):
                raise RuntimeError('predicted final pose outside field tolerance')
            return minimum, state
        if not v:
            # Skip the stationary gear-change dwell. Adapter holds the steering.
            tracker.hold_until = 0.
            tracker.last_delta = 0.
            guard.record(tick*.1, 0., 0.)
            continue
        v, delta, info = guard.project(state, v, delta, tick*.1, tick*.1)
        if info['stop']:
            raise RuntimeError('predicted articulation stop')
        tracker.last_delta = delta
        sweep = stopping_sweep(state, v, delta, previous, rate, geometry)
        previous = float(np.clip(delta, previous-rate*.1, previous+rate*.1))
        guard.record(tick*.1, v, previous)
        yaw_rate = v/geometry.wheelbase*math.tan(previous)
        for _ in range(2):
            level, _, _ = adapter.convert(v, yaw_rate, .05)
            angle = -level*(left if level < 0 else right)/7
            state = step(state, v, angle, .05, geometry)
            sweep.append(state)
        valid, distances = grid.validate_path(sweep, footprints)
        if not valid:
            raise RuntimeError(f'predicted clearance or hinge stop at {tick*.1:.1f}s')
        minimum = min(minimum, float(distances.min()))
    raise RuntimeError('field preview failed to finish')
