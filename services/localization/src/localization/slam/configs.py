"""stella_vslam configuration (YAML text sent to the engine in the session hello).

Intrinsics provenance is carried with every run (`intrinsics.source`):
- tum_fr1 / tum_fr2 / tum_fr3 : published calibration of the TUM RGB-D cameras (stella_vslam example values)
- calibrated                  : data/calibrations/<robot_id>.json (chessboard calibration of the MechDog camera)
- assumed                     : NOT measured — fx derived from LOC_ASSUMED_HFOV_DEG. SLAM may still track, but
                                the reconstruction is distorted by the focal-length error.
"""

from __future__ import annotations

import json
from dataclasses import dataclass

# TUM RGB-D (https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats#intrinsic_camera_calibration_of_the_kinect)
TUM_INTRINSICS = {
    "freiburg1": dict(fx=517.306408, fy=516.469215, cx=318.643040, cy=255.313989,
                      k1=0.262383, k2=-0.953104, p1=-0.005358, p2=0.002628, k3=1.163314),
    "freiburg2": dict(fx=520.908620, fy=521.007327, cx=325.141442, cy=249.701764,
                      k1=0.231222, k2=-0.784899, p1=-0.003257, p2=-0.000105, k3=0.917205),
    "freiburg3": dict(fx=535.4, fy=539.2, cx=320.1, cy=247.6, k1=0.0, k2=0.0, p1=0.0, p2=0.0, k3=0.0),
}


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    fps: float
    k1: float = 0.0
    k2: float = 0.0
    p1: float = 0.0
    p2: float = 0.0
    k3: float = 0.0
    source: str = "assumed"
    note: str | None = None

    def to_dict(self) -> dict:
        return dict(self.__dict__)


def tum_intrinsics(dataset_name: str, fps: float, width: int = 640) -> Intrinsics:
    """`width` < 640 for derived (downscaled) copies: fx, fy, cx, cy scale linearly, distortion is unchanged."""
    s = width / 640.0
    for key, v in TUM_INTRINSICS.items():
        if key in dataset_name:
            v = dict(v)
            for k in ("fx", "fy", "cx", "cy"):
                v[k] *= s
            note = f"TUM RGB-D {key} published calibration" + (f", scaled x{s:g} for a derived copy" if s != 1 else "")
            return Intrinsics(width=int(640 * s), height=int(480 * s), fps=round(fps or 30.0, 1),
                              source=f"tum_fr{key[-1]}" + ("_scaled" if s != 1 else ""), note=note, **v)
    raise ValueError(f"unknown TUM camera for {dataset_name!r} (expected freiburg1/2/3 in the name)")


def from_camera_model(model, fps: float) -> Intrinsics:
    """`model` is localization.calibration.model.CameraModel (calibrated or assumed)."""
    d = list(model.dist.ravel()) + [0.0] * 5
    return Intrinsics(fx=model.fx, fy=model.fy, cx=model.cx, cy=model.cy, width=int(model.image_size[0]),
                      height=int(model.image_size[1]), fps=round(fps or 8.0, 1), k1=float(d[0]), k2=float(d[1]),
                      p1=float(d[2]), p2=float(d[3]), k3=float(d[4]), source=model.source, note=model.note)


def build_config_yaml(intr: Intrinsics, overrides: dict | None = None) -> str:
    """`overrides`: {"Section.key": value} applied last (recorded in the run's engine_config.yaml).
    Note: stella_vslam has no max-keypoint setting; keypoint density is controlled by Preprocessing.min_size."""
    small = intr.width * intr.height <= 320 * 240
    cfg = {
        "Camera": {
            "name": f"dogistics {intr.source} {intr.width}x{intr.height}",
            "setup": "monocular", "model": "perspective",
            "fx": intr.fx, "fy": intr.fy, "cx": intr.cx, "cy": intr.cy,
            "k1": intr.k1, "k2": intr.k2, "p1": intr.p1, "p2": intr.p2, "k3": intr.k3,
            "fps": intr.fps, "cols": intr.width, "rows": intr.height,
            # the engine decodes with cv::imdecode -> BGR
            "color_order": "BGR",
        },
        # 320x240: min_size 200 + lower FAST thresholds. Measured on the derived 320x240 / 7.5 fps TUM fr1_xyz copy:
        # min_size 400 -> init failed or late (frame 43..never), 200 + FAST 12/5 -> init at frame 2-3 (README §14.4).
        "Preprocessing": {"min_size": 200 if small else 800},
        "Feature": {"name": "dogistics ORB", "scale_factor": 1.2, "num_levels": 6 if small else 8,
                    "ini_fast_threshold": 12 if small else 20, "min_fast_threshold": 5 if small else 7},
        "Mapping": {"baseline_dist_thr_ratio": 0.02, "redundant_obs_ratio_thr": 0.9,
                    "num_covisibilities_for_landmark_generation": 20,
                    "num_covisibilities_for_landmark_fusion": 20},
    }
    for key, val in (overrides or {}).items():
        sec, _, k = key.partition(".")
        if not k:
            raise ValueError(f"override {key!r} must be Section.key")
        cfg.setdefault(sec, {})[k] = val
    # YAML is a superset of JSON; the engine parses this with yaml-cpp.
    return json.dumps(cfg, indent=1)
