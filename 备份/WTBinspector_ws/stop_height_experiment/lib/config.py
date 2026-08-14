"""Frozen v1 thresholds for the five-bag stop-height benchmark."""

from dataclasses import dataclass
from typing import Tuple


METHOD_NAMES = (
    "TowerTransition",
    "Cluster4",
    "FrontGeometry",
    "M1Map",
    "M4BlindSeed",
    "M5Map",
    "RGBYDepth",
    "LateFusion",
)

SEEDS = tuple(range(10))
EXPECTED_ANGLES_DEG = (0.0, 15.0, 30.0, 60.0, 90.0)


@dataclass(frozen=True)
class ExperimentConfig:
    burn_in_s: float = 5.0
    update_period_s: float = 0.10
    window_s: float = 1.0
    vote_window: int = 5
    vote_required: int = 4
    hub_mad_limit_m: float = 0.50
    pass_band_m: float = 2.0
    rgb_depth_sync_s: float = 0.08
    fusion_sync_s: float = 0.20
    fusion_pixel_limit: float = 30.0
    fusion_height_limit_m: float = 1.0
    front_confidence: float = 0.55
    rgb_y_confidence: float = 0.45
    voxel_size_m: float = 0.20
    min_branch_length_m: float = 2.0
    max_points: int = 12000
    cluster_radius_m: float = 1.20
    min_cluster_points: int = 12
    min_blade_length_m: float = 3.0
    min_blade_elongation: float = 1.35
    blade_angle_tolerance_deg: float = 35.0
    angle_match_tolerance_deg: float = 0.2
    required_above_hub_m: float = 5.0
    trial_timeout_s: float = 120.0
    camera_xyz_body: Tuple[float, float, float] = (0.11, 0.0, 0.0)


DEFAULT_CONFIG = ExperimentConfig()
