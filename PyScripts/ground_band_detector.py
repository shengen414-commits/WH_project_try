"""Match a straight dark stripe of constant ground width in a calibrated image."""
import math

import cv2
import numpy as np

try:
    from .camera_line_detector import empty_result, to_gray
    from .vehicle_state.vision import validate_camera
except ImportError:
    from camera_line_detector import empty_result, to_gray
    from vehicle_state.vision import validate_camera


class GroundBandDetector:
    STEP = .004

    def __init__(self, config, calibration, tape_width_mm=0, *, extend_search=False):
        self.config = config
        self.image_size = None
        if calibration is None:
            return
        calibration = validate_camera(calibration)
        self.image_size = calibration['image_size']
        self.k = np.array(calibration['camera_matrix'], dtype=np.float64)
        self.distortion = np.array(calibration['dist_coeffs'], dtype=np.float64)
        self.inverse = np.linalg.inv(calibration['homography'])
        self.inverse_k = np.linalg.inv(self.k)
        self.hull = cv2.perspectiveTransform(
            np.array(calibration['image_hull'], dtype=np.float64).reshape(-1, 1, 2),
            np.array(calibration['homography'], dtype=np.float64))[:, 0]
        lower, upper = self.hull.min(axis=0), self.hull.max(axis=0)
        if (not np.isfinite(self.hull).all() or lower[0] < 0 or upper[0] > 4 or
                max(abs(lower[1]), abs(upper[1])) > 1 or
                upper[0] - lower[0] < .15 or upper[0] - lower[0] > 1.5):
            raise ValueError('地面标定范围不适合暗带预览')
        longitudinal_margin = .30 if extend_search else 0
        lateral_margin = .06 if extend_search else 0
        lower[1] -= lateral_margin
        upper += [longitudinal_margin, lateral_margin]
        self.x = np.arange(lower[0], upper[0], self.STEP * 2)
        self.y = np.arange(lower[1], upper[1], self.STEP)
        if len(self.y) < 8:
            raise ValueError('地面标定横向范围太窄')
        xx, yy = np.meshgrid(self.x, self.y, indexing='ij')
        self.ground = np.stack((xx, yy), axis=-1)
        ground_polygon = np.rint((self.hull - lower) / [self.STEP * 2, self.STEP]).astype(np.int32)
        self.valid = np.zeros(xx.shape, dtype=np.uint8)
        cv2.fillConvexPoly(self.valid, ground_polygon[:, ::-1].copy(), 1)
        self.search_hull = None
        if extend_search:
            dx = round(longitudinal_margin / (self.STEP * 2))
            dy = round(lateral_margin / self.STEP)
            # Grow toward the road ahead only; keep the near limit clear of the car.
            self.valid = cv2.dilate(self.valid, np.ones((dx+1, 2*dy+1), np.uint8), anchor=(dy,dx))
            contours, _ = cv2.findContours(self.valid, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                pixels = max(contours, key=cv2.contourArea)[:,0,::-1]
                self.search_hull = lower + pixels * [self.STEP * 2, self.STEP]
        self.valid = cv2.erode(self.valid, np.ones((3, 3), np.uint8),
                               borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
        self.map_size = None
        self.reference_x = float(self.x.mean())
        self.slopes = np.arange(-.56, .57, .04)
        drift = np.rint(self.slopes[:, None] * (self.x - self.reference_x) / self.STEP).astype(np.int32)
        self.center_indices = drift[:, None, :] + np.arange(len(self.y), dtype=np.int32)[None, :, None]
        self.row_indices = np.arange(len(self.x))
        widths = [tape_width_mm] if tape_width_mm else range(30, 91, 10)
        self.templates = []
        for width_mm in widths:
            half = max(2, round(width_mm / (2000 * self.STEP)))
            shoulder = max(2, math.ceil(half * .65))
            margin = half + shoulder
            if 2 * margin + 1 < len(self.y):
                self.templates.append((half, shoulder))
        # The calibrated region gives a more reliable width estimate than
        # reflections at the furthest, extrapolated edge of the search.
        self.width_seed = GroundBandDetector(config, calibration) if extend_search and not tape_width_mm else None

    def _pixels(self, ground, size):
        shape = ground.shape
        undistorted = cv2.perspectiveTransform(ground.reshape(-1, 1, 2), self.inverse)[:, 0]
        rays = np.c_[undistorted, np.ones(len(undistorted))] @ self.inverse_k.T
        pixels = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), self.k, self.distortion)[0]
        pixels = (pixels.reshape(shape) + .5) * (np.array(size) / self.image_size) - .5
        return pixels

    def _scores(self, gray, preferred_half=None):
        size = list(gray.shape[::-1])
        if self.map_size != size:
            pixels = self._pixels(self.ground, size).astype(np.float32)
            self.map_x, self.map_y = pixels[:, :, 0].copy(), pixels[:, :, 1].copy()
            x, y = self.map_x, self.map_y
            self.inside = self.valid & (x >= 1) & (x < size[0]-2) & (y >= 1) & (y < size[1]-2)
            self.map_size = size
        view = cv2.remap(gray, self.map_x, self.map_y, cv2.INTER_LINEAR).astype(np.float32)
        if not self.inside.any():
            return []
        # Clip only the bright tail, so isolated reflections cannot supply both shoulders.
        cap = np.percentile(view[self.inside], 90) + 12
        view = np.minimum(view, cap)
        sums = np.pad(view.cumsum(axis=1), ((0, 0), (1, 0)))
        counts = np.pad(self.inside.cumsum(axis=1), ((0, 0), (1, 0)))
        fits = []
        for half, shoulder in self.templates:
            if preferred_half is not None and half != preferred_half:
                continue
            margin = half + shoulder
            centers = np.arange(margin, len(self.y) - margin)
            left, right = centers - half, centers + half + 1
            center = (sums[:, right] - sums[:, left]) / (2*half + 1)
            before = (sums[:, left] - sums[:, left-shoulder]) / shoulder
            after = (sums[:, right+shoulder] - sums[:, right]) / shoulder
            contrast = np.minimum(before, after) - center
            # A dark hairline can lower the center average. Also require dark
            # support just inside both expected tape edges.
            edge_depth = max(2, half//2)
            left_inside = (sums[:, left+edge_depth] - sums[:, left]) / edge_depth
            right_inside = (sums[:, right] - sums[:, right-edge_depth]) / edge_depth
            edges = np.minimum(before-left_inside, after-right_inside)
            valid = counts[:, right+shoulder] - counts[:, left-shoulder] == 2*margin + 1
            evidence = np.where(valid & (contrast >= 1.5) & (edges >= .8), contrast, -np.inf)
            indices = np.clip(self.center_indices-margin, 0, len(centers)-1)
            usable = valid[self.row_indices, indices] & (self.center_indices >= margin) & (
                self.center_indices < len(self.y)-margin)
            values = evidence[self.row_indices, indices]
            support = usable & np.isfinite(values)
            count = usable.sum(axis=-1)
            votes = support.sum(axis=-1)
            fits_ok = (count >= max(20, len(self.x)*.55)) & (votes >= count*.60)
            # Require evidence in the near and far portions of the calibrated patch.
            third = max(1, len(self.x)//3)
            fits_ok &= (support[:, :, :third].sum(axis=-1) >= 3) & (
                support[:, :, -third:].sum(axis=-1) >= 3)
            score = np.where(support, np.clip(values, 0, 14), np.where(usable, -2, 0)).sum(axis=-1) / len(self.x)
            score[~fits_ok] = -np.inf
            # Keep separated local peaks so neighboring bins do not hide a second stripe.
            for _ in range(5):
                i, j = np.unravel_index(np.argmax(score), score.shape)
                rank = float(score[i, j])
                if rank < 2:
                    break
                fits.append((rank, int(votes[i, j]), i, j, half, support[i, j], evidence, margin))
                score[max(0, i-2):i+3, max(0, j-3):j+4] = -np.inf
        return fits

    def detect(self, frame):
        gray = to_gray(frame)
        h, w = gray.shape
        result = empty_result('ground_band_missing_calibration', w, h)
        result['roi'] = [0, round(h*self.config.roi_top), w-1, h-1]
        if self.image_size is None:
            return result, None, gray
        polygon = self._pixels(self.hull, [w, h])
        search_polygon = self._pixels(self.search_hull, [w,h]) if self.search_hull is not None else polygon
        bounds = np.clip(np.r_[search_polygon.min(axis=0), search_polygon.max(axis=0)], 0, [w-1,h-1,w-1,h-1])
        result.update(reason='ground_band_no_match', ground_hull=polygon.tolist(), roi=bounds.tolist())
        if self.search_hull is not None:
            result['ground_search_hull'] = search_polygon.tolist()
        if not self.templates:
            result['reason'] = 'ground_band_width_outside_calibration'
            return result, None, gray
        preferred_half = None
        if self.width_seed is not None:
            seed, _, _ = self.width_seed.detect(gray)
            if seed['valid'] and seed['confidence'] >= .6:
                preferred_half = round(seed['ground_width_mm'] / (2000 * self.STEP))
        fits = self._scores(gray, preferred_half)
        if not fits:
            return result, None, gray
        fits.sort(key=lambda v: v[0], reverse=True)
        score, votes, i, j, half, support, evidence, margin = fits[0]
        observed_x = self.x[support]
        near, far = observed_x[0], observed_x[-1]
        def line_y(index, center, x):
            return self.y[center] + self.slopes[index]*(x-self.reference_x)

        endpoints = line_y(i, j, np.array([near, far]))
        for other_score, _, k, l, *_ in fits[1:]:
            if other_score < score*.80:
                break
            other = line_y(k, l, np.array([near, far]))
            if np.max(np.abs(other-endpoints)) > max(.024, half*self.STEP):
                result['reason'] = 'ambiguous_lines'
                return result, None, gray
        if far-near < .15:
            return result, None, gray
        xx = np.linspace(near, far, 24)
        line = self._pixels(np.c_[xx, line_y(i, j, xx)], [w,h])
        target_x = near + (far-near)*(1-self.config.lookahead)
        ahead = self._pixels(np.array([[target_x, line_y(i, j, target_x)]]), [w,h])[0]
        angle = math.degrees(math.atan2(ahead[0]-line[0, 0], line[0, 1]-ahead[1]))
        target = self.config.target_x*w
        coverage = votes/len(self.x)
        # Recheck actual row evidence near the winning template. The fusion
        # adapter receives these measured centers, not points sampled on the fit.
        rows = np.flatnonzero(support)
        if len(rows) > 18:
            rows = rows[np.rint(np.linspace(0, len(rows)-1, 18)).astype(int)]
        candidates = self.center_indices[i, j, rows, None] + np.arange(-2, 3)
        columns = np.clip(candidates-margin, 0, evidence.shape[1]-1)
        strengths = evidence[rows[:, None], columns] - .2*np.abs(np.arange(-2, 3))
        strengths[(candidates < margin) | (candidates >= len(self.y)-margin)] = -np.inf
        columns = candidates[np.arange(len(rows)), np.argmax(strengths, axis=1)]
        points = self._pixels(np.c_[self.x[rows], self.y[columns]], [w,h])
        result.update(valid=True, reason='ok', model='ground_band',
                      confidence=min(.95, coverage*(.42 + .58*min(1., score/8))),
                      near_error_px=float(line[0, 0]-target), near_error_norm=float((line[0, 0]-target)/(w/2)),
                      lookahead_error_norm=float((ahead[0]-target)/(w/2)), image_angle_deg=angle,
                      near_xy=line[0].tolist(), lookahead_xy=ahead.tolist(), centerline=line.tolist(),
                      points=points.tolist(), coverage=coverage, ground_width_mm=round(2*half*self.STEP*1000))
        return result, None, gray
