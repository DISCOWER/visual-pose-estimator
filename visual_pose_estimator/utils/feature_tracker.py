"""
feature_tracker.py
------------------
OpenCV stand-in for the OAK-D on-device FeatureTracker (Shi-Tomasi corners per
cell + pyramidal Lucas-Kanade with forward-backward check, persistent ids).

Used by sparse_front_end_sim (Gazebo RGB image) and camera_femto_bolt (IR image).
"""

import cv2
import numpy as np


class FeatureTracker:
    """
    Mimics the OAK-D FeatureTracker with OpenCV.

    - Image divided into n_cells_x × n_cells_y cells, each with its own budget
      (target_total / n_cells); empty slots are refilled per cell.
    - Tracked features have priority; they are never removed for a full cell.
    - New feature entry: Shi-Tomasi corner (quality_level), sub-pixel refined,
      min-eigenvalue floor, min_dist_sq spacing, cell not full.
    - Removal: failed / large forward-backward LK error, out of image,
      or older than max_track_age frames.
    - Persistent integer ids across frames (for TEASER++ correspondences).
    """

    def __init__(self,
                 img_w: int = 640,
                 img_h: int = 360,
                 n_cells_x: int = 4,
                 n_cells_y: int = 4,
                 target_total: int = 320,
                 quality_level: float = 0.15,
                 min_dist_sq: float = 50.0,
                 lk_win_size: int = 21,
                 lk_levels: int = 3,
                 fb_error_thresh: float = 1.0,
                 max_track_age: int = 60):
        self.img_w, self.img_h = img_w, img_h
        self.nx, self.ny       = n_cells_x, n_cells_y
        self.n_cells           = n_cells_x * n_cells_y
        self.target_per_cell   = max(1, target_total // self.n_cells)
        self.target_total      = target_total
        self.quality_level     = quality_level
        self.min_dist_sq       = min_dist_sq
        self.fb_thresh         = fb_error_thresh
        self.max_track_age     = max_track_age

        self.lk_params = dict(
            winSize=(lk_win_size, lk_win_size),
            maxLevel=lk_levels,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01),
        )

        # State
        self._prev_grey: np.ndarray | None = None
        self._tracked:   dict[int, np.ndarray] = {}   # {id: [u, v]}
        self._track_age: dict[int, int]        = {}   # {id: age_frames}
        self._next_id:   int = 0

        self.min_eig_floor = 1e-3

    def reset(self):
        self._prev_grey  = None
        self._tracked    = {}
        self._track_age  = {}

    def remove(self, fid: int):
        """Drop a feature by id (e.g. no valid depth)."""
        self._tracked.pop(fid, None)
        self._track_age.pop(fid, None)

    def _cell_idx(self, u: float, v: float) -> int:
        cx = int(min(u / self.img_w * self.nx, self.nx - 1))
        cy = int(min(v / self.img_h * self.ny, self.ny - 1))
        return cy * self.nx + cx

    def _cell_bounds(self, cell_idx: int):
        """(u0, u1, v0, v1) pixel bounds of a cell."""
        cx  = cell_idx % self.nx
        cy  = cell_idx // self.nx
        cw  = self.img_w / self.nx
        ch  = self.img_h / self.ny
        return int(cx * cw), int((cx + 1) * cw), int(cy * ch), int((cy + 1) * ch)

    def _too_close(self, u: float, v: float,
                   existing_pts: list[np.ndarray]) -> bool:
        for pt in existing_pts:
            if (u - pt[0]) ** 2 + (v - pt[1]) ** 2 < self.min_dist_sq:
                return True
        return False

    def process(self, grey: np.ndarray
                ) -> tuple[dict[int, np.ndarray], list[int]]:
        """
        Process one greyscale frame.
        Returns (tracked {id: [u, v]}, new_ids detected this frame).
        """
        h, w = grey.shape

        # ── Bootstrap ─────────────────────────────────────────
        if self._prev_grey is None or not self._tracked:
            self._prev_grey = grey.copy()
            self._tracked   = {}
            self._track_age = {}
            new_ids = self._detect_new_features(grey, w, h)
            return dict(self._tracked), new_ids

        # ── Step 1: LK optical flow on existing tracks ────────
        ids  = list(self._tracked.keys())
        pts0 = np.array([self._tracked[i] for i in ids],
                        dtype=np.float32).reshape(-1, 1, 2)

        pts1, st_fwd, _ = cv2.calcOpticalFlowPyrLK(
            self._prev_grey, grey, pts0, None, **self.lk_params)
        pts0b, st_bwd, _ = cv2.calcOpticalFlowPyrLK(
            grey, self._prev_grey, pts1, None, **self.lk_params)

        fb_err = np.abs(pts0 - pts0b).reshape(-1, 2).max(axis=1)
        good   = (st_fwd.ravel() == 1) & (st_bwd.ravel() == 1) \
                 & (fb_err < self.fb_thresh)

        # ── Step 2: keep good tracks, evict old/bad ones ──────
        new_tracked: dict[int, np.ndarray] = {}
        new_age:     dict[int, int]        = {}
        for i, (fid, keep) in enumerate(zip(ids, good)):
            if not keep:
                continue
            age = self._track_age.get(fid, 0) + 1
            if age > self.max_track_age:
                continue
            pt = pts1[i].ravel()
            if pt[0] < 0 or pt[0] >= w or pt[1] < 0 or pt[1] >= h:
                continue
            new_tracked[fid] = pt
            new_age[fid]     = age

        self._tracked   = new_tracked
        self._track_age = new_age

        # ── Step 3: per-cell detection to fill empty slots ────
        cell_counts = [0] * self.n_cells
        for pt in self._tracked.values():
            cell_counts[self._cell_idx(pt[0], pt[1])] += 1

        new_ids = self._detect_new_features(grey, w, h, cell_counts)

        self._prev_grey = grey.copy()
        return dict(self._tracked), new_ids

    def _detect_new_features(self, grey: np.ndarray,
                             w: int, h: int,
                             cell_counts: list[int] | None = None
                             ) -> list[int]:
        """Detect new corners in each under-filled cell; returns the new ids."""
        if cell_counts is None:
            cell_counts = [0] * self.n_cells

        existing_pts = list(self._tracked.values())
        new_ids: list[int] = []

        for cell_idx in range(self.n_cells):
            slots = self.target_per_cell - cell_counts[cell_idx]
            if slots <= 0:
                continue

            u0, u1, v0, v1 = self._cell_bounds(cell_idx)
            u0, u1 = max(0, u0), min(w, u1)
            v0, v1 = max(0, v0), min(h, v1)
            if u1 <= u0 or v1 <= v0:
                continue

            cell_grey = grey[v0:v1, u0:u1]

            corners = cv2.goodFeaturesToTrack(
                cell_grey,
                maxCorners=slots,
                qualityLevel=self.quality_level,
                minDistance=np.sqrt(self.min_dist_sq),
                useHarrisDetector=False,
            )

            if corners is not None and len(corners) > 0:
                corners = np.ascontiguousarray(corners, dtype=np.float32)

                criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
                corners = cv2.cornerSubPix(cell_grey, corners, (5, 5), (-1, -1), criteria)

                # Absolute cornerness gate — reject edge-like points that slide.
                eig = cv2.cornerMinEigenVal(cell_grey, blockSize=3, ksize=3)
                ch, cw = cell_grey.shape

                for corner in corners:
                    c, r = corner[0]
                    # Clamp lookup indices — subpix can nudge a point just outside.
                    ri = int(min(max(round(r), 0), ch - 1))
                    ci = int(min(max(round(c), 0), cw - 1))
                    if eig[ri, ci] < self.min_eig_floor:
                        continue

                    u = float(c + u0)
                    v = float(r + v0)
                    if self._too_close(u, v, existing_pts):
                        continue

                    pt = np.array([u, v], dtype=np.float32)
                    self._tracked[self._next_id]   = pt
                    self._track_age[self._next_id] = 0
                    existing_pts.append(pt)
                    new_ids.append(self._next_id)
                    self._next_id += 1

        return new_ids

