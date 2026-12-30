"""Compare live LiDAR returns with the two structures of a confirmed bay."""

import math

import numpy as np
from scipy.spatial import cKDTree


class BayScanMatcher:
    """Fit a small pose correction to locally linear parts of the stored structure edges."""

    def __init__(self, components, resolution):
        points = np.concatenate(components)
        structure = np.repeat([0, 1], [len(part) for part in components])
        # LiDAR returns on the boundary of an occupied footprint. Keep cells
        # with a missing immediate neighbor, including thin observed surfaces.
        neighbors = cKDTree(points).query_ball_point(points, 1.05*resolution, return_length=True)
        boundary = neighbors < 5
        self.points = points[boundary]
        self.structure = structure[boundary]
        self.tree = cKDTree(self.points)
        self.normals = np.zeros_like(self.points)
        for i, indices in enumerate(self.tree.query_ball_point(self.points, 3*resolution)):
            if len(indices) < 4:
                continue
            neighbors = self.points[indices]
            offsets = neighbors-neighbors.mean(axis=0)
            variances, axes = np.linalg.eigh(offsets.T @ offsets)
            if variances[-1] > 1e-9 and variances[0] <= .2*variances[-1]:
                self.normals[i] = axes[:, 0]

    def check(self, scan_xy, scanner_xy):
        """Return support from each car and a candidate map-frame correction, if constrained."""
        distances, nearest = self.tree.query(scan_xy)
        close = np.flatnonzero(distances <= .18)
        # Count a map cell once, even if several neighboring beams hit it.
        order = close[np.argsort(distances[close])]
        _, first = np.unique(nearest[order], return_index=True)
        hits = order[first]
        indices = nearest[hits]
        returns = np.bincount(self.structure[indices], minlength=2).tolist()
        result = {'returns': returns, 'status': 'pair_not_visible'}
        if min(returns) < 4:
            return result

        linear = np.any(self.normals[indices], axis=1)
        normals = self.normals[indices[linear]]
        support = np.bincount(self.structure[indices[linear]], minlength=2).tolist()
        result.update(status='insufficient_edge_support', support=support)
        if min(support) < 3:
            return result

        points = scan_xy[hits[linear]]
        pivot = points.mean(axis=0)
        offsets = points-pivot
        lever = max(.5, np.sqrt(np.mean(np.sum(offsets**2, axis=1))))
        yaw_column = (offsets[:, 0]*normals[:, 1]-offsets[:, 1]*normals[:, 0])/lever
        jacobian = np.column_stack((normals, yaw_column))
        residual = np.sum((self.points[indices[linear]]-points)*normals, axis=1)
        delta, _, _, singular = np.linalg.lstsq(jacobian, residual, rcond=None)
        if singular[-1] < .15*singular[0]:
            result['status'] = 'pose_underconstrained'
            return result

        angle = float(delta[2]/lever)
        cosine, sine = math.cos(angle), math.sin(angle)
        rotation = np.array([[cosine, -sine], [sine, cosine]])
        shift = delta[:2]+(rotation-np.eye(2)) @ (scanner_xy-pivot)
        aligned = offsets @ rotation.T+pivot+delta[:2]
        remaining = np.sum((self.points[indices[linear]]-aligned)*normals, axis=1)
        rms = float(np.sqrt(np.mean(remaining**2)))
        result['residual_m'] = rms
        if np.linalg.norm(shift) > .15 or abs(angle) > math.radians(5) or rms > .06:
            result['status'] = 'inconsistent_match'
            return result

        result.update(status='matched', correction_xy_m=shift.tolist(), correction_yaw_rad=angle)
        return result
