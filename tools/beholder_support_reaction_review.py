"""Offline review of one calibration window; no live support or motion verdict.

SI units throughout. Each row describes one complete physics step. Zero impulse
is a measurement only when the producer confirms full capture of that step.
"""

from dataclasses import dataclass
from enum import Enum, auto
import math


class CalibrationCase(Enum):
    TEST_ONLY = auto()
    RESERVE_ONLY = auto()
    BOTH = auto()


@dataclass(frozen=True)
class ReactionBinding:
    world_id: str
    body_id: str
    configuration_id: str
    test_pair_id: str
    reserve_pair_id: str


@dataclass(frozen=True)
class ReactionStep:
    binding: ReactionBinding
    index: int
    dt_s: float
    test_impulse_ns: float
    reserve_impulse_ns: float
    vz_before_mps: float
    vz_after_mps: float
    capture_complete: bool
    unexpected_load_path: bool


@dataclass(frozen=True)
class CalibrationReview:
    passed: bool
    reason: str
    duration_s: float
    test_force_n: float
    reserve_force_n: float
    weight_n: float
    balance_error_n: float


def _finite(value):
    return type(value) in (int, float) and abs(value) <= 1e100 and math.isfinite(value)


def review_calibration_window(binding, case, steps, *, first_step, expected_steps,
                              max_duration_s, mass_kg, gravity_down_mps2,
                              unloaded_max_n, loaded_min_n, balance_tolerance_n,
                              speed_limit_mps, acceleration_limit_mps2):
    """Check a declared window, not the truth or provenance of producer flags.

    Force classification uses signed mean upward reactions. A negative reaction
    outside the unloaded band is neither a valid zero nor a loaded reading.
    """
    if (type(binding) is not ReactionBinding or type(case) is not CalibrationCase
            or any(type(v) is not str or not v.strip() for v in (
                binding.world_id, binding.body_id, binding.configuration_id,
                binding.test_pair_id, binding.reserve_pair_id))
            or binding.test_pair_id == binding.reserve_pair_id):
        raise ValueError('Invalid calibration identity or case')
    if (type(first_step) is not int or first_step < 0 or type(expected_steps) is not int
            or not 1 <= expected_steps <= 4096 or type(steps) not in (list, tuple)
            or len(steps) != expected_steps):
        raise ValueError('Incomplete or unbounded declared physics window')
    settings = (max_duration_s, mass_kg, gravity_down_mps2, unloaded_max_n,
                loaded_min_n, balance_tolerance_n, speed_limit_mps, acceleration_limit_mps2)
    if (not all(_finite(v) and v > 0 for v in settings)
            or unloaded_max_n >= loaded_min_n):
        raise ValueError('Explicit positive budgets and disjoint force bands required')
    weight = mass_kg * gravity_down_mps2
    if not 0 < balance_tolerance_n < weight or loaded_min_n > weight:
        raise ValueError('Force budgets inconsistent with fixture weight')

    steady = True
    previous = None
    for index, step in enumerate(steps, first_step):
        if (type(step) is not ReactionStep or step.binding != binding
                or type(step.index) is not int or step.index != index
                or step.capture_complete is not True or step.unexpected_load_path is not False):
            raise ValueError(f'Unadmitted physics step {index}')
        values = (step.dt_s, step.test_impulse_ns, step.reserve_impulse_ns,
                  step.vz_before_mps, step.vz_after_mps)
        if not all(_finite(v) for v in values) or step.dt_s <= 0:
            raise ValueError(f'Invalid measurement at physics step {index}')
        if previous is not None and previous != step.vz_before_mps:
            raise ValueError(f'Discontinuous velocity at physics step {index}')
        previous = step.vz_after_mps
        steady &= (max(abs(step.vz_before_mps), abs(step.vz_after_mps)) <= speed_limit_mps
                   and abs(step.vz_after_mps - step.vz_before_mps) <= acceleration_limit_mps2 * step.dt_s)

    duration = math.fsum(step.dt_s for step in steps)
    if not 0 < duration <= max_duration_s:
        raise ValueError('Physics window exceeds duration budget')
    test = math.fsum(step.test_impulse_ns for step in steps) / duration
    reserve = math.fsum(step.reserve_impulse_ns for step in steps) / duration
    error = abs(test + reserve - weight)
    if not all(map(math.isfinite, (test, reserve, error))):
        raise ValueError('Nonfinite derived reaction')
    if not steady:
        reason = 'not_steady'
    elif error > balance_tolerance_n:
        reason = 'weight_balance'
    else:
        def matches(force, loaded):
            return force >= loaded_min_n if loaded else abs(force) <= unloaded_max_n

        reason = ('passed' if matches(test, case is not CalibrationCase.RESERVE_ONLY)
                  and matches(reserve, case is not CalibrationCase.TEST_ONLY) else 'control_reaction')
    return CalibrationReview(reason == 'passed', reason, duration, test, reserve, weight, error)
