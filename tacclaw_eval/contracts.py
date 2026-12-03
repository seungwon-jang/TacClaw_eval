"""Data passed between device, inference and user-interface workers."""

from dataclasses import dataclass
import os
from typing import Mapping

import numpy as np


NS = 1_000_000_000


@dataclass(frozen=True, slots=True)
class Frame:
    stream: str
    data: np.ndarray
    exposure_ns: int
    received_ns: int
    boot_id: str
    sequence: int | None = None
    encoded_ns: int | None = None
    force: tuple[float, ...] | None = None


@dataclass(frozen=True, slots=True)
class SensorBundle:
    frames: Mapping[str, Frame]
    sample_ns: int
    skew_ns: int
    epoch: int = 0
    timing_error_ns: int = 0


@dataclass(frozen=True, slots=True)
class WorkerStatus:
    state: str
    detail: str = ""
    generation: int = 0
    sample_ns: int | None = None
    retries: int = 0


@dataclass(frozen=True, slots=True)
class ArmState:
    received_ns: int
    pose6: tuple[float, ...]
    joints: tuple[float, ...]
    success_rate: float
    reflex_count: int
    mode: int
    source_timestamp_ns: int | None = None  # NUC-reported clock; not yet synchronized


@dataclass(frozen=True, slots=True)
class GripperState:
    received_ns: int
    width_m: float | None
    raw_position: int
    position_unit: str = "sdk_position"  # 0–1000 after referencing, or signed encoder_counts.


@dataclass(frozen=True, slots=True)
class Observation:
    sensors: SensorBundle
    arm: ArmState
    gripper: GripperState
    prompt: str


@dataclass(frozen=True, slots=True)
class Action:
    # O_T_EE in Franka base coordinates: xyz metres, rotation vector radians.
    pose6: tuple[float, ...]
    width_m: float


def pin_current_thread(cpus):
    """Set this worker's affinity on Linux, leaving it unchanged for None/empty."""
    if cpus:
        requested = set(cpus)
        available = os.sched_getaffinity(0)
        if not requested <= available:
            raise ValueError(f"CPU affinity {sorted(requested)} outside {sorted(available)}")
        os.sched_setaffinity(0, requested)
