"""Actuator-aware path refinement and tracking for the instrumented field rig."""
import math
import time

import numpy as np
from scipy.optimize import least_squares

from tractor_parking_controller import Controller
from tractor_trailer_hybrid_astar import Path
from tractor_trailer_model import wrap


def spatial_derivative(states, curvature, geometry):
    """4D bicycle/trailer model parameterized by signed travel distance."""
    tractor, trailer = states[2:]
    hinge = tractor-trailer
    return np.stack((np.cos(tractor), np.sin(tractor), curvature,
                     (np.sin(hinge)-geometry.hitch_offset*curvature*np.cos(hinge))
                     / geometry.trailer_length))


def advance(states, distance, curvature, geometry):
    heading_at_midpoint = states+distance/2*spatial_derivative(states, curvature, geometry)
    return states+distance*spatial_derivative(heading_at_midpoint, curvature, geometry)


def refine_field_path(path, geometry, speed, rate, initial_steering):
    """Regenerate the reference from its exact start under the field steering slew."""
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
    initial = unwrapped[0]

    def rollout(commands):
        state = np.broadcast_to(initial[:, None], (4, commands.shape[1]))
        steering = np.full(commands.shape[1], initial_steering)
        states = []
        for length, gear, index in zip(lengths, gears, controls):
            change = rate*length/speed
            steering = np.clip(commands[index], steering-change, steering+change)
            state = advance(state, length*gear, np.tan(steering)/geometry.wheelbase, geometry)
            states.append(state)
        return np.stack(states).transpose(0, 2, 1)

    def errors(commands):
        diff = rollout(commands)-refs[:, None, :]
        shape = (diff*np.array([3., 4., 1.1, 1.3])).transpose(1, 0, 2).reshape(commands.shape[1], -1)
        return np.column_stack((shape, diff[-1]*[18., 30., 12., 18.],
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
        # Predict 0.84 m with three integration samples per control interval.
        points = np.minimum(self.arc+.035*np.arange(1, 25), self.cumulative[end])
        distances = np.diff(np.r_[self.arc, points])
        if distances[0] <= 1e-9:
            distances[0] = .01
        references, feeds = zip(*(self.reference(value, end) for value in points))
        desired = np.asarray(feeds[::3])

        def errors(commands):
            steering = np.full(commands.shape[1], self.last_delta)
            predicted = np.broadcast_to(state[:, None], (4, commands.shape[1]))
            errors_by_step = []
            for i, (distance, reference) in enumerate(zip(distances, references)):
                if distance <= 1e-9:
                    continue
                change = self.rate*distance/self.speed
                applied = np.clip(commands[i//3], steering-change, steering+change)
                curvature = np.tan((steering+applied)/2)/self.geometry.wheelbase
                predicted = advance(predicted, gear*distance, curvature, self.geometry)
                steering = applied
                if i%3 == 2 or i == len(distances)-1 or distances[i+1] <= 1e-9:
                    diff = predicted-reference[:, None]
                    diff[2:] = wrap(diff[2:])
                    errors_by_step.append(diff*np.array([3., 6., 2., 4.])[:, None])
            errors_by_step.append((commands-desired[:, None])*.13)
            return np.concatenate(errors_by_step)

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
