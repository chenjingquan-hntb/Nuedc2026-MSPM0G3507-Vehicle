#!/usr/bin/env python3
"""BMI088 data audit and executable reference for the firmware attitude filter."""

from __future__ import annotations

import argparse
import json
import math
import random
import statistics
from pathlib import Path
from typing import Iterable


GRAVITY_MG = 1000.0
ACCEL_FULL_WEIGHT_MG = 50.0
ACCEL_REJECT_MG = 200.0
CALIBRATION_TIME_S = 5.0
CALIBRATION_GYRO_MAX_DPS = 30.0
ACCEL_TRUST_MIN = 0.8
MOTION_TIME_CONSTANT_S = 0.05
STATIONARY_GYRO_DPS = 1.2
STATIONARY_ENTER_S = 0.5
STATIONARY_EXIT_S = 0.5
STATIONARY_EXIT_LEVEL = 0.2
BIAS_TIME_CONSTANT_S = 20.0
GRAVITY_GAIN = 2.5
TEMPERATURE_WINDOW_S = 0.5
TEMPERATURE_MIN_SPAN_C = 5.0
TEMPERATURE_MIN_M2_C2 = 20.0
TEMPERATURE_MIN_OBSERVATIONS = 20
TEMPERATURE_SLOPE_MAX_DPS_PER_C = 0.5
TEMPERATURE_EXTRAPOLATION_MAX_C = 2.0
PROFILE_VEHICLE = "vehicle"
PROFILE_GIMBAL = "gimbal"
UINT32_MASK = 0xFFFFFFFF
UINT32_HALF_RANGE = 0x80000000


def vector_norm(vector: Iterable[float]) -> float:
    return math.sqrt(sum(value * value for value in vector))


def normalize_quaternion(quaternion: list[float]) -> list[float]:
    norm = vector_norm(quaternion)
    if norm < 1.0e-9:
        raise ValueError("zero quaternion")
    return [value / norm for value in quaternion]


def integrate_quaternion(
    quaternion: list[float], omega_rad_s: list[float], dt_s: float
) -> list[float]:
    w, x, y, z = quaternion
    gx, gy, gz = omega_rad_s
    derivative = [
        -0.5 * ((x * gx) + (y * gy) + (z * gz)),
        0.5 * ((w * gx) + (y * gz) - (z * gy)),
        0.5 * ((w * gy) - (x * gz) + (z * gx)),
        0.5 * ((w * gz) + (x * gy) - (y * gx)),
    ]
    return normalize_quaternion(
        [value + (delta * dt_s) for value, delta in zip(quaternion, derivative)]
    )


def multiply_quaternion(left: list[float], right: list[float]) -> list[float]:
    lw, lx, ly, lz = left
    rw, rx, ry, rz = right
    return normalize_quaternion([
        (lw * rw) - (lx * rx) - (ly * ry) - (lz * rz),
        (lw * rx) + (lx * rw) + (ly * rz) - (lz * ry),
        (lw * ry) - (lx * rz) + (ly * rw) + (lz * rx),
        (lw * rz) + (lx * ry) - (ly * rx) + (lz * rw),
    ])


def relative_body_rotation(
    from_rotation: list[float], to_rotation: list[float]
) -> list[float]:
    to_inverse = [to_rotation[0], -to_rotation[1],
                  -to_rotation[2], -to_rotation[3]]
    return multiply_quaternion(to_inverse, from_rotation)


def rotate_vector(quaternion: list[float], vector: list[float]) -> list[float]:
    """Rotate a vector with the same optimized formula used by the firmware."""
    w, x, y, z = quaternion
    vx, vy, vz = vector
    cross = [(y * vz) - (z * vy), (z * vx) - (x * vz),
             (x * vy) - (y * vx)]
    second = [(y * cross[2]) - (z * cross[1]),
              (z * cross[0]) - (x * cross[2]),
              (x * cross[1]) - (y * cross[0])]
    return [value + (2.0 * w * first) + (2.0 * second_value)
            for value, first, second_value in zip(vector, cross, second)]


def camera_relative_rotation(
    body_rotation: list[float], body_to_camera: list[float]
) -> list[float]:
    camera_to_body = [body_to_camera[0], -body_to_camera[1],
                      -body_to_camera[2], -body_to_camera[3]]
    return multiply_quaternion(
        multiply_quaternion(body_to_camera, body_rotation), camera_to_body
    )


def timestamp_after(left_ms: int, right_ms: int) -> bool:
    delta_ms = (left_ms - right_ms) & UINT32_MASK
    return delta_ms != 0 and delta_ms < UINT32_HALF_RANGE


def interpolate_quaternion(
    left: list[float], right: list[float], alpha: float
) -> list[float]:
    dot = sum(a * b for a, b in zip(left, right))
    adjusted = [-value for value in right] if dot < 0.0 else right
    return normalize_quaternion([
        a + (alpha * (b - a)) for a, b in zip(left, adjusted)
    ])


def history_rotation_at(
    entries: list[tuple[int, list[float]]], timestamp_ms: int
) -> list[float]:
    if timestamp_after(entries[0][0], timestamp_ms):
        raise ValueError("history does not cover requested timestamp")
    if timestamp_after(timestamp_ms, entries[-1][0]):
        raise ValueError("history does not cover requested timestamp")
    left_time, left_rotation = entries[0]
    if timestamp_ms == left_time:
        return list(left_rotation)
    for right_time, right_rotation in entries[1:]:
        if timestamp_ms == right_time:
            return list(right_rotation)
        if timestamp_after(right_time, timestamp_ms):
            interval_ms = (right_time - left_time) & UINT32_MASK
            offset_ms = (timestamp_ms - left_time) & UINT32_MASK
            return interpolate_quaternion(
                left_rotation, right_rotation, offset_ms / interval_ms
            )
        left_time, left_rotation = right_time, right_rotation
    raise ValueError("history lookup failed")


def build_gyro_history(
    start_timestamp_ms: int, rates_dps: list[list[float]], dt_s: float,
    initial_rate_dps: list[float] | None = None
) -> list[tuple[int, list[float]]]:
    timestamp_ms = start_timestamp_ms
    rotation = [1.0, 0.0, 0.0, 0.0]
    previous_rate = ([0.0, 0.0, 0.0] if initial_rate_dps is None
                     else list(initial_rate_dps))
    entries = [(timestamp_ms, list(rotation))]
    step_ms = round(dt_s * 1000.0)
    for rate_dps in rates_dps:
        average_rate = [
            0.5 * (previous + current)
            for previous, current in zip(previous_rate, rate_dps)
        ]
        rotation = integrate_quaternion(
            rotation, [math.radians(value) for value in average_rate], dt_s
        )
        timestamp_ms = (timestamp_ms + step_ms) & UINT32_MASK
        entries.append((timestamp_ms, list(rotation)))
        previous_rate = list(rate_dps)
    return entries


def query_gyro_history(
    entries: list[tuple[int, list[float]]], from_ms: int, to_ms: int
) -> list[float]:
    interval_ms = (to_ms - from_ms) & UINT32_MASK
    if interval_ms >= UINT32_HALF_RANGE or interval_ms > 120:
        raise ValueError("relative rotation interval out of range")
    from_rotation = history_rotation_at(entries, from_ms)
    to_rotation = history_rotation_at(entries, to_ms)
    return relative_body_rotation(from_rotation, to_rotation)


def quaternion_error_deg(left: list[float], right: list[float]) -> float:
    dot = abs(sum(a * b for a, b in zip(left, right)))
    return math.degrees(2.0 * math.acos(max(-1.0, min(1.0, dot))))


def gravity_in_body(quaternion: list[float]) -> list[float]:
    w, x, y, z = quaternion
    return [
        2.0 * ((x * z) - (w * y)) * GRAVITY_MG,
        2.0 * ((w * x) + (y * z)) * GRAVITY_MG,
        ((w * w) - (x * x) - (y * y) + (z * z)) * GRAVITY_MG,
    ]


def wrap_degrees(angle_deg: float) -> float:
    return ((angle_deg + 180.0) % 360.0) - 180.0


class TemperatureModel:
    """Welford online regression equivalent to attitude_temperature.c."""

    def __init__(
        self, enabled: bool, prior_slope: list[float] | None = None,
        prior_range: tuple[float, float] | None = None
    ) -> None:
        self.enabled = enabled
        self.prior_slope = None if prior_slope is None else list(prior_slope)
        self.prior_range = prior_range
        self.ready = False
        self.using_prior = False
        self.mean_temperature = 0.0
        self.minimum_temperature = 0.0
        self.maximum_temperature = 0.0
        self.prediction_minimum = 0.0
        self.prediction_maximum = 0.0
        self.temperature_m2 = 0.0
        self.mean_bias = [0.0, 0.0, 0.0]
        self.covariance = [0.0, 0.0, 0.0]
        self.slope = [0.0, 0.0, 0.0]
        self.observation_count = 0
        self.reset_window()

    def reset_window(self) -> None:
        self.window_temperature_sum = 0.0
        self.window_gyro_sum = [0.0, 0.0, 0.0]
        self.window_elapsed = 0.0
        self.window_sample_count = 0

    def initialize(self, temperature_c: float, bias_dps: list[float]) -> None:
        enabled = self.enabled
        prior_slope = self.prior_slope
        prior_range = self.prior_range
        self.__init__(enabled, prior_slope, prior_range)
        self.mean_temperature = temperature_c
        self.minimum_temperature = temperature_c
        self.maximum_temperature = temperature_c
        self.prediction_minimum = temperature_c
        self.prediction_maximum = temperature_c
        self.mean_bias = list(bias_dps)
        self.observation_count = 1
        if enabled and prior_slope is not None and prior_range is not None:
            self.slope = list(prior_slope)
            self.prediction_minimum, self.prediction_maximum = prior_range
            self.using_prior = True
            self.ready = True

    def update_regression(self, temperature_c: float, bias_dps: list[float]) -> None:
        self.observation_count += 1
        inverse_count = 1.0 / self.observation_count
        temperature_delta = temperature_c - self.mean_temperature
        bias_delta = [value - mean for value, mean in zip(bias_dps, self.mean_bias)]
        self.mean_temperature += temperature_delta * inverse_count
        self.mean_bias = [
            mean + (delta * inverse_count)
            for mean, delta in zip(self.mean_bias, bias_delta)
        ]
        self.temperature_m2 += temperature_delta * (
            temperature_c - self.mean_temperature
        )
        self.covariance = [
            covariance + temperature_delta * (value - mean)
            for covariance, value, mean in zip(
                self.covariance, bias_dps, self.mean_bias
            )
        ]
        self.minimum_temperature = min(self.minimum_temperature, temperature_c)
        self.maximum_temperature = max(self.maximum_temperature, temperature_c)
        span_c = self.maximum_temperature - self.minimum_temperature
        if (
            self.observation_count < TEMPERATURE_MIN_OBSERVATIONS
            or span_c < TEMPERATURE_MIN_SPAN_C
            or self.temperature_m2 < TEMPERATURE_MIN_M2_C2
        ):
            return
        self.slope = [
            max(
                -TEMPERATURE_SLOPE_MAX_DPS_PER_C,
                min(TEMPERATURE_SLOPE_MAX_DPS_PER_C, value / self.temperature_m2),
            )
            for value in self.covariance
        ]
        self.prediction_minimum = self.minimum_temperature
        self.prediction_maximum = self.maximum_temperature
        self.using_prior = False
        self.ready = True

    def observe(
        self, temperature_c: float, gyro_dps: list[float], dt_s: float
    ) -> None:
        self.window_temperature_sum += temperature_c
        self.window_gyro_sum = [
            total + value for total, value in zip(self.window_gyro_sum, gyro_dps)
        ]
        self.window_elapsed += dt_s
        self.window_sample_count += 1
        if self.window_elapsed + (0.5 * dt_s) < TEMPERATURE_WINDOW_S:
            return
        inverse_count = 1.0 / self.window_sample_count
        temperature_mean = self.window_temperature_sum * inverse_count
        bias_mean = [value * inverse_count for value in self.window_gyro_sum]
        self.update_regression(temperature_mean, bias_mean)
        self.reset_window()

    def predict(self, temperature_c: float, fallback_bias: list[float]) -> list[float]:
        if not self.enabled or not self.ready:
            return list(fallback_bias)
        temperature_limited = max(
            self.prediction_minimum - TEMPERATURE_EXTRAPOLATION_MAX_C,
            min(
                self.prediction_maximum + TEMPERATURE_EXTRAPOLATION_MAX_C,
                temperature_c,
            ),
        )
        temperature_delta = temperature_limited - self.mean_temperature
        return [
            mean + (slope * temperature_delta)
            for mean, slope in zip(self.mean_bias, self.slope)
        ]


class AttitudeReference:
    """Equation-equivalent, readable reference for Module/attitude.c."""

    def __init__(
        self, temperature_compensation: bool = True,
        temperature_prior_slope: list[float] | None = None,
        temperature_prior_range: tuple[float, float] | None = None,
        gyro_scale: list[float] | None = None,
        profile: str = PROFILE_VEHICLE
    ) -> None:
        if profile not in (PROFILE_VEHICLE, PROFILE_GIMBAL):
            raise ValueError(f"unsupported attitude profile: {profile}")
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.bias = [0.0, 0.0, 0.0]
        self.motion = [0.0, 0.0, 0.0]
        self.pending_rotation = [0.0, 0.0, 0.0]
        self.accel_sum = [0.0, 0.0, 0.0]
        self.gyro_sum = [0.0, 0.0, 0.0]
        self.temperature_sum = 0.0
        self.temperature_model = TemperatureModel(
            temperature_compensation, temperature_prior_slope,
            temperature_prior_range
        )
        self.gyro_scale = [1.0, 1.0, 1.0] if gyro_scale is None else list(gyro_scale)
        self.profile = profile
        self.motion_expected = profile == PROFILE_GIMBAL
        self.angular_rate = [0.0, 0.0, 0.0]
        self.last_temperature = 0.0
        self.calibration_elapsed_s = 0.0
        self.calibration_samples = 0
        self.stationary_confidence = 0.0
        self.ready = False
        self.stationary = False
        self.accel_reject_count = 0

    def set_motion_expected(self, expected: bool) -> None:
        self.motion_expected = expected

    @staticmethod
    def accel_weight(accel_mg: list[float]) -> tuple[float, float]:
        accel_norm = vector_norm(accel_mg)
        deviation_mg = abs(accel_norm - GRAVITY_MG)
        if deviation_mg <= ACCEL_FULL_WEIGHT_MG:
            return accel_norm, 1.0
        if deviation_mg >= ACCEL_REJECT_MG:
            return accel_norm, 0.0
        weight = (ACCEL_REJECT_MG - deviation_mg) / (
            ACCEL_REJECT_MG - ACCEL_FULL_WEIGHT_MG
        )
        return accel_norm, weight

    def align_from_accel(self, accel_mg: list[float]) -> None:
        roll = math.atan2(accel_mg[1], accel_mg[2])
        horizontal = math.hypot(accel_mg[1], accel_mg[2])
        pitch = math.atan2(-accel_mg[0], horizontal)
        cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
        cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
        self.q = normalize_quaternion([cr * cp, sr * cp, cr * sp, -sr * sp])

    def update_calibration(
        self, accel_mg: list[float], gyro_dps: list[float], temperature_c: float,
        dt_s: float, weight: float
    ) -> None:
        motion_forced = self.profile == PROFILE_GIMBAL and self.motion_expected
        if (motion_forced or weight < ACCEL_TRUST_MIN
                or vector_norm(gyro_dps) > CALIBRATION_GYRO_MAX_DPS):
            self.accel_sum = [0.0, 0.0, 0.0]
            self.gyro_sum = [0.0, 0.0, 0.0]
            self.temperature_sum = 0.0
            self.calibration_elapsed_s = 0.0
            self.calibration_samples = 0
            return
        self.accel_sum = [a + b for a, b in zip(self.accel_sum, accel_mg)]
        self.gyro_sum = [a + b for a, b in zip(self.gyro_sum, gyro_dps)]
        self.temperature_sum += temperature_c
        self.calibration_elapsed_s += dt_s
        self.calibration_samples += 1
        if self.calibration_elapsed_s + (0.5 * dt_s) < CALIBRATION_TIME_S:
            return
        inverse_count = 1.0 / self.calibration_samples
        self.bias = [value * inverse_count for value in self.gyro_sum]
        self.last_temperature = self.temperature_sum * inverse_count
        self.temperature_model.initialize(self.last_temperature, self.bias)
        mean_accel = [value * inverse_count for value in self.accel_sum]
        self.align_from_accel(mean_accel)
        self.ready = True
        self.stationary = True
        self.stationary_confidence = 1.0

    def update_stationary(
        self, gyro_dps: list[float], gyro_bias_dps: list[float],
        dt_s: float, weight: float
    ) -> bool:
        motion_corrected = [a - b for a, b in zip(self.motion, gyro_bias_dps)]
        raw_corrected = [a - b for a, b in zip(gyro_dps, gyro_bias_dps)]
        raw_norm = vector_norm(raw_corrected)
        sensor_candidate = (
            weight >= ACCEL_TRUST_MIN
            and vector_norm(motion_corrected) < STATIONARY_GYRO_DPS
            and raw_norm < CALIBRATION_GYRO_MAX_DPS
        )
        if self.profile == PROFILE_GIMBAL and self.motion_expected:
            self.stationary = False
            self.stationary_confidence = 0.0
            return False
        delta = dt_s / (
            STATIONARY_ENTER_S if sensor_candidate else STATIONARY_EXIT_S
        )
        self.stationary_confidence += delta if sensor_candidate else -delta
        self.stationary_confidence = min(1.0, max(0.0, self.stationary_confidence))
        if raw_norm >= CALIBRATION_GYRO_MAX_DPS or weight <= 0.0:
            self.stationary = False
            self.stationary_confidence = 0.0
        elif self.stationary and self.stationary_confidence <= STATIONARY_EXIT_LEVEL:
            self.stationary = False
        elif not self.stationary and self.stationary_confidence >= 1.0:
            self.stationary = True
        if self.profile == PROFILE_GIMBAL:
            return sensor_candidate and self.stationary
        return sensor_candidate

    def update(
        self, accel_mg: list[float], gyro_dps: list[float], dt_s: float,
        temperature_c: float = 25.0
    ) -> None:
        alpha = dt_s / (MOTION_TIME_CONSTANT_S + dt_s)
        self.motion = [
            old + alpha * (new - old) for old, new in zip(self.motion, gyro_dps)
        ]
        accel_norm, weight = self.accel_weight(accel_mg)
        if weight <= 0.0:
            self.accel_reject_count += 1
        self.last_temperature = temperature_c
        if not self.ready:
            self.update_calibration(
                accel_mg, gyro_dps, temperature_c, dt_s, weight
            )
            return
        effective_bias = self.temperature_model.predict(temperature_c, self.bias)
        self.angular_rate = [
            (rate - bias) * scale
            for rate, bias, scale in zip(gyro_dps, effective_bias, self.gyro_scale)
        ]
        was_stationary = self.stationary
        bias_allowed = self.update_stationary(
            gyro_dps, effective_bias, dt_s, weight
        )
        if bias_allowed:
            alpha = dt_s / (BIAS_TIME_CONSTANT_S + dt_s)
            self.bias = [
                old + alpha * (new - old) for old, new in zip(self.bias, gyro_dps)
            ]
            self.temperature_model.observe(temperature_c, gyro_dps, dt_s)
        else:
            self.temperature_model.reset_window()
        omega = [
            math.radians((a - b) * scale)
            for a, b, scale in zip(gyro_dps, effective_bias, self.gyro_scale)
        ]
        if was_stationary:
            if bias_allowed:
                self.pending_rotation = [0.0, 0.0, 0.0]
            else:
                self.pending_rotation = [
                    pending + (rate * dt_s)
                    for pending, rate in zip(self.pending_rotation, omega)
                ]
            if self.stationary:
                omega = [0.0, 0.0, 0.0]
            else:
                omega = [value / dt_s for value in self.pending_rotation]
                self.pending_rotation = [0.0, 0.0, 0.0]
        if weight > 0.0 and accel_norm > 1.0e-6:
            measured = [value / accel_norm for value in accel_mg]
            estimated = [value / GRAVITY_MG for value in gravity_in_body(self.q)]
            error = [
                measured[1] * estimated[2] - measured[2] * estimated[1],
                measured[2] * estimated[0] - measured[0] * estimated[2],
                measured[0] * estimated[1] - measured[1] * estimated[0],
            ]
            omega = [
                value + GRAVITY_GAIN * weight * correction
                for value, correction in zip(omega, error)
            ]
        self.q = integrate_quaternion(self.q, omega, dt_s)

    def euler_deg(self) -> list[float]:
        w, x, y, z = self.q
        pitch_sine = max(-1.0, min(1.0, 2.0 * ((w * y) - (z * x))))
        return [
            math.degrees(math.atan2(2.0 * ((w * x) + (y * z)), 1.0 - 2.0 * (x * x + y * y))),
            math.degrees(math.asin(pitch_sine)),
            math.degrees(math.atan2(2.0 * ((w * z) + (x * y)), 1.0 - 2.0 * (y * y + z * z))),
        ]


def sensor_noise(time_s: float) -> list[float]:
    return [
        0.7 * math.sin(73.0 * time_s),
        0.8 * math.sin((91.0 * time_s) + 0.3),
        1.1 * math.sin((113.0 * time_s) + 0.9),
    ]


def run_synthetic_scenario(
    duration_s: float, rate_at_time, accel_adjustment=None, noise_at_time=None,
    temperature_at_time=None, thermal_slope=None,
    temperature_compensation: bool = True, sensor_correction_scale=None,
    estimator_scale=None, temperature_prior_slope=None,
    temperature_prior_range=None
) -> tuple[AttitudeReference, list[float], list[list[float]]]:
    dt_s = 0.002
    estimator = AttitudeReference(
        temperature_compensation, temperature_prior_slope,
        temperature_prior_range, estimator_scale
    )
    truth_q = [1.0, 0.0, 0.0, 0.0]
    history: list[list[float]] = []
    bias = [0.25, -0.18, 0.35]
    slope = [0.0, 0.0, 0.0] if thermal_slope is None else list(thermal_slope)
    correction_scale = ([1.0, 1.0, 1.0] if sensor_correction_scale is None
                        else list(sensor_correction_scale))
    for index in range(round(duration_s / dt_s)):
        time_s = index * dt_s
        true_rate_dps = list(rate_at_time(time_s))
        truth_q = integrate_quaternion(
            truth_q, [math.radians(value) for value in true_rate_dps], dt_s
        )
        accel_mg = gravity_in_body(truth_q)
        if accel_adjustment is not None:
            accel_mg = accel_adjustment(time_s, accel_mg)
        noise = sensor_noise(time_s) if noise_at_time is None else noise_at_time(time_s)
        temperature_c = 25.0 if temperature_at_time is None else temperature_at_time(time_s)
        sampled_time_s = math.floor(time_s)
        sampled_temperature_c = 25.0 if temperature_at_time is None else temperature_at_time(sampled_time_s)
        gyro_dps = [
            (rate / scale) + offset + (coefficient * (temperature_c - 25.0))
            + disturbance
            for rate, offset, coefficient, disturbance, scale in zip(
                true_rate_dps, bias, slope, noise, correction_scale
            )
        ]
        estimator.update(
            accel_mg, gyro_dps, dt_s, sampled_temperature_c
        )
        history.append(estimator.euler_deg())
    return estimator, truth_q, history


def run_self_tests() -> dict[str, dict[str, float]]:
    results: dict[str, dict[str, float]] = {}

    yaw_filter, yaw_truth, _ = run_synthetic_scenario(
        15.0, lambda t: (0.0, 0.0, 90.0 if 6.0 <= t < 10.0 else 0.0)
    )
    yaw_error = wrap_degrees(yaw_filter.euler_deg()[2])
    results["yaw_360_return"] = {
        "yaw_error_deg": abs(yaw_error),
        "truth_w": yaw_truth[0],
    }
    if abs(yaw_error) > 0.5:
        raise AssertionError(f"360 deg yaw error {yaw_error:.6f} deg")

    slow_rate_dps = 3.0
    slow_start_s = 6.0
    slow_end_s = slow_start_s + (360.0 / slow_rate_dps)
    slow_filter, _, _ = run_synthetic_scenario(
        slow_end_s + 3.0,
        lambda t: (0.0, 0.0, slow_rate_dps if slow_start_s <= t < slow_end_s else 0.0),
    )
    slow_error = wrap_degrees(slow_filter.euler_deg()[2])
    results["yaw_360_slow"] = {"yaw_error_deg": abs(slow_error)}
    if abs(slow_error) > 0.5:
        raise AssertionError(f"slow 360 deg yaw error {slow_error:.6f} deg")

    tilt_filter, _, _ = run_synthetic_scenario(
        15.0,
        lambda t: (0.0, 45.0 if 6.0 <= t < 8.0 else (-45.0 if 8.0 <= t < 10.0 else 0.0), 0.0),
    )
    tilt_euler = tilt_filter.euler_deg()
    results["pitch_return"] = {
        "roll_error_deg": abs(tilt_euler[0]),
        "pitch_error_deg": abs(tilt_euler[1]),
        "yaw_error_deg": abs(tilt_euler[2]),
    }
    if max(abs(tilt_euler[0]), abs(tilt_euler[1])) > 0.5:
        raise AssertionError(f"pitch return error {tilt_euler}")

    def shock(time_s: float, accel_mg: list[float]) -> list[float]:
        if 7.0 <= time_s < 8.0:
            return [accel_mg[0] + 1000.0, accel_mg[1], accel_mg[2]]
        return accel_mg

    shock_filter, _, _ = run_synthetic_scenario(
        12.0, lambda _t: (0.0, 0.0, 0.0), shock
    )
    shock_euler = shock_filter.euler_deg()
    results["linear_accel_rejection"] = {
        "roll_error_deg": abs(shock_euler[0]),
        "pitch_error_deg": abs(shock_euler[1]),
        "rejected_samples": float(shock_filter.accel_reject_count),
    }
    if max(abs(shock_euler[0]), abs(shock_euler[1])) > 1.0:
        raise AssertionError(f"linear acceleration recovery error {shock_euler}")

    static_filter, _, static_history = run_synthetic_scenario(
        65.0, lambda _t: (0.0, 0.0, 0.0)
    )
    settled_yaw = [sample[2] for sample in static_history[3000:]]
    yaw_peak_to_peak = max(settled_yaw) - min(settled_yaw)
    results["static_60s"] = {"yaw_peak_to_peak_deg": yaw_peak_to_peak}
    if yaw_peak_to_peak > 0.2:
        raise AssertionError(f"static yaw peak-to-peak {yaw_peak_to_peak:.6f} deg")

    random_source = random.Random(20260710)

    def broadband_noise(_time_s: float) -> list[float]:
        return [
            random_source.gauss(0.0, 3.454857),
            random_source.gauss(0.0, 4.510656),
            random_source.gauss(0.0, 6.050673),
        ]

    broadband_filter, _, broadband_history = run_synthetic_scenario(
        65.0, lambda _t: (0.0, 0.0, 0.0), noise_at_time=broadband_noise
    )
    broadband_yaw = [sample[2] for sample in broadband_history[3000:]]
    broadband_peak_to_peak = max(broadband_yaw) - min(broadband_yaw)
    results["broadband_static_60s"] = {
        "yaw_peak_to_peak_deg": broadband_peak_to_peak,
        "stationary": float(broadband_filter.stationary),
    }
    if broadband_peak_to_peak > 0.2:
        raise AssertionError(
            f"broadband static yaw peak-to-peak {broadband_peak_to_peak:.6f} deg"
        )

    def thermal_profile(time_s: float) -> float:
        if time_s < 100.0:
            return 20.0 + (20.0 * time_s / 100.0)
        if time_s < 180.0:
            return 40.0 - (15.0 * (time_s - 100.0) / 80.0)
        if time_s < 200.0:
            return 25.0 + (15.0 * (time_s - 180.0) / 20.0)
        return 40.0

    def thermal_rate(time_s: float) -> tuple[float, float, float]:
        return (0.0, 0.0, 18.0 if 180.0 <= time_s < 200.0 else 0.0)

    thermal_slope = [0.03, -0.04, 0.08]
    compensated_filter, _, _ = run_synthetic_scenario(
        205.0, thermal_rate, temperature_at_time=thermal_profile,
        thermal_slope=thermal_slope, temperature_compensation=True
    )
    fallback_filter, _, _ = run_synthetic_scenario(
        205.0, thermal_rate, temperature_at_time=thermal_profile,
        thermal_slope=thermal_slope, temperature_compensation=False
    )
    compensated_error = abs(wrap_degrees(compensated_filter.euler_deg()[2]))
    fallback_error = abs(wrap_degrees(fallback_filter.euler_deg()[2]))
    slope_error = max(
        abs(actual - estimated)
        for actual, estimated in zip(
            thermal_slope, compensated_filter.temperature_model.slope
        )
    )
    results["temperature_drift"] = {
        "compensated_yaw_error_deg": compensated_error,
        "fallback_yaw_error_deg": fallback_error,
        "maximum_slope_error_dps_per_c": slope_error,
        "temperature_span_c": compensated_filter.temperature_model.maximum_temperature
        - compensated_filter.temperature_model.minimum_temperature,
    }
    if not compensated_filter.temperature_model.ready:
        raise AssertionError("temperature model did not become ready")
    if compensated_error > 0.8:
        raise AssertionError(f"temperature compensated yaw error {compensated_error:.6f} deg")
    if fallback_error < 5.0:
        raise AssertionError(f"fallback yaw error too small to exercise drift: {fallback_error:.6f}")
    if slope_error > 0.01:
        raise AssertionError(f"temperature slope error {slope_error:.6f} dps/C")

    def prior_temperature(time_s: float) -> float:
        if time_s < 6.0:
            return 25.0
        return min(35.0, 25.0 + (2.5 * (time_s - 6.0)))

    prior_filter, _, _ = run_synthetic_scenario(
        15.0, lambda t: (0.0, 0.0, 90.0 if 6.0 <= t < 10.0 else 0.0),
        temperature_at_time=prior_temperature, thermal_slope=thermal_slope,
        temperature_prior_slope=thermal_slope,
        temperature_prior_range=(20.0, 40.0)
    )
    prior_yaw_error = abs(wrap_degrees(prior_filter.euler_deg()[2]))
    results["temperature_prior"] = {"yaw_error_deg": prior_yaw_error}
    if prior_yaw_error > 0.8:
        raise AssertionError(f"temperature prior yaw error {prior_yaw_error:.6f} deg")

    correction_scale = [1.0, 1.0, 1.025]
    scaled_filter, _, _ = run_synthetic_scenario(
        15.0, lambda t: (0.0, 0.0, 90.0 if 6.0 <= t < 10.0 else 0.0),
        sensor_correction_scale=correction_scale,
        estimator_scale=correction_scale
    )
    unscaled_filter, _, _ = run_synthetic_scenario(
        15.0, lambda t: (0.0, 0.0, 90.0 if 6.0 <= t < 10.0 else 0.0),
        sensor_correction_scale=correction_scale
    )
    scaled_error = abs(wrap_degrees(scaled_filter.euler_deg()[2]))
    unscaled_error = abs(wrap_degrees(unscaled_filter.euler_deg()[2]))
    results["gyro_scale"] = {"scaled_yaw_error_deg": scaled_error,
                             "unscaled_yaw_error_deg": unscaled_error}
    if scaled_error > 0.5 or unscaled_error < 5.0:
        raise AssertionError(f"gyro scale regression failed: {results['gyro_scale']}")

    gimbal_filter = AttitudeReference(profile=PROFILE_GIMBAL)
    gimbal_bias = [0.25, -0.18, 0.35]
    for _index in range(round(CALIBRATION_TIME_S / 0.002)):
        gimbal_filter.update([0.0, 0.0, GRAVITY_MG], gimbal_bias, 0.002)
    if gimbal_filter.ready or gimbal_filter.calibration_samples != 0:
        raise AssertionError("gimbal calibration ignored the motion gate")
    gimbal_filter.set_motion_expected(False)
    for _index in range(round(CALIBRATION_TIME_S / 0.002)):
        gimbal_filter.update([0.0, 0.0, GRAVITY_MG], gimbal_bias, 0.002)
    if not gimbal_filter.ready:
        raise AssertionError("gimbal profile calibration did not complete")
    gimbal_filter.set_motion_expected(True)
    bias_before_motion = list(gimbal_filter.bias)
    slow_rate_dps = 0.5
    motion_duration_s = 4.0
    for _index in range(round(motion_duration_s / 0.002)):
        gyro_dps = [gimbal_bias[0], gimbal_bias[1],
                    gimbal_bias[2] + slow_rate_dps]
        gimbal_filter.update([0.0, 0.0, GRAVITY_MG], gyro_dps, 0.002)
    gimbal_yaw = gimbal_filter.euler_deg()[2]
    expected_yaw = slow_rate_dps * motion_duration_s
    bias_change = max(
        abs(after - before)
        for after, before in zip(gimbal_filter.bias, bias_before_motion)
    )
    rate_error = abs(gimbal_filter.angular_rate[2] - slow_rate_dps)
    results["gimbal_slow_motion"] = {
        "yaw_error_deg": abs(gimbal_yaw - expected_yaw),
        "maximum_bias_change_dps": bias_change,
        "angular_rate_error_dps": rate_error,
    }
    if abs(gimbal_yaw - expected_yaw) > 0.05:
        raise AssertionError(f"gimbal slow motion was suppressed: {gimbal_yaw}")
    if bias_change > 1.0e-6 or rate_error > 1.0e-6:
        raise AssertionError(f"gimbal motion gate failed: {results['gimbal_slow_motion']}")

    timing_pattern_us = [1500, 2500, 2000, 2400]
    counter_us = 65000
    previous_us = counter_us
    rate_dps = 120.0
    actual_angle_deg = 0.0
    fixed_angle_deg = 0.0
    truth_angle_deg = 0.0
    wrap_count = 0
    for delta_us in timing_pattern_us * 100:
        next_counter_us = (counter_us + delta_us) & 0xFFFF
        if next_counter_us < counter_us:
            wrap_count += 1
        counter_us = next_counter_us
        measured_us = (counter_us - previous_us) & 0xFFFF
        previous_us = counter_us
        if measured_us != delta_us:
            raise AssertionError("16-bit timestamp wrap calculation failed")
        actual_angle_deg += rate_dps * measured_us * 1.0e-6
        fixed_angle_deg += rate_dps * 0.002
        truth_angle_deg += rate_dps * delta_us * 1.0e-6
    actual_error_deg = abs(actual_angle_deg - truth_angle_deg)
    fixed_error_deg = abs(fixed_angle_deg - truth_angle_deg)
    results["variable_dt_timing"] = {
        "actual_dt_error_deg": actual_error_deg,
        "fixed_2ms_error_deg": fixed_error_deg,
        "counter_wrap_count": float(wrap_count),
    }
    if actual_error_deg > 1.0e-9 or fixed_error_deg < 1.0:
        raise AssertionError(f"variable dt regression failed: {results['variable_dt_timing']}")

    steady_rate = [0.0, 0.0, 90.0]
    steady_history = build_gyro_history(
        5000, [steady_rate] * 60, 0.002, steady_rate
    )
    steady_errors: dict[str, float] = {}
    for interval_ms in (20, 50, 100):
        relative = query_gyro_history(
            steady_history, 5120 - interval_ms, 5120
        )
        relative_yaw_deg = math.degrees(
            2.0 * math.atan2(relative[3], relative[0])
        )
        error_deg = abs(relative_yaw_deg + (90.0 * interval_ms * 0.001))
        steady_errors[f"{interval_ms}ms_error_deg"] = error_deg
        if error_deg > 0.05:
            raise AssertionError(f"steady history error: {steady_errors}")
    interpolated = query_gyro_history(steady_history, 5021, 5119)
    interpolated_yaw_deg = math.degrees(
        2.0 * math.atan2(interpolated[3], interpolated[0])
    )
    interpolation_error_deg = abs(interpolated_yaw_deg + 8.82)
    if interpolation_error_deg > 0.05:
        raise AssertionError(f"history interpolation error {interpolation_error_deg}")

    acceleration = 4000.0
    acceleration_rates = [
        [0.0, 0.0, acceleration * index * 0.002]
        for index in range(1, 26)
    ]
    acceleration_history = build_gyro_history(
        6000, acceleration_rates, 0.002
    )
    acceleration_relative = query_gyro_history(
        acceleration_history, 6000, 6050
    )
    acceleration_yaw_deg = math.degrees(2.0 * math.atan2(
        acceleration_relative[3], acceleration_relative[0]
    ))
    acceleration_error_deg = abs(acceleration_yaw_deg + 5.0)
    if acceleration_error_deg > 0.10:
        raise AssertionError(f"acceleration history error {acceleration_error_deg}")

    reversal_rates = [
        [0.0, 0.0, 100.0 - (4000.0 * index * 0.002)]
        for index in range(1, 26)
    ]
    reversal_history = build_gyro_history(
        7000, reversal_rates, 0.002, [0.0, 0.0, 100.0]
    )
    reversal_relative = query_gyro_history(reversal_history, 7000, 7050)
    reversal_yaw_deg = math.degrees(2.0 * math.atan2(
        reversal_relative[3], reversal_relative[0]
    ))
    if abs(reversal_yaw_deg) > 0.10:
        raise AssertionError(f"reversal history error {reversal_yaw_deg}")

    combined_rate = [30.0, 45.0, 60.0]
    combined_history = build_gyro_history(
        8000, [combined_rate] * 50, 0.002, combined_rate
    )
    combined_relative = query_gyro_history(combined_history, 8020, 8100)
    reference_delta = [1.0, 0.0, 0.0, 0.0]
    for _index in range(8000):
        reference_delta = integrate_quaternion(
            reference_delta,
            [math.radians(value) for value in combined_rate], 0.00001
        )
    combined_expected = [reference_delta[0], -reference_delta[1],
                         -reference_delta[2], -reference_delta[3]]
    combined_error_deg = quaternion_error_deg(
        combined_relative, combined_expected
    )
    if combined_error_deg > 0.15:
        raise AssertionError(f"combined-axis history error {combined_error_deg}")

    wrap_start_ms = (UINT32_MASK - 40) & UINT32_MASK
    wrap_history = build_gyro_history(
        wrap_start_ms, [steady_rate] * 60, 0.002, steady_rate
    )
    wrap_relative = query_gyro_history(wrap_history, UINT32_MASK - 20, 39)
    wrap_yaw_deg = math.degrees(2.0 * math.atan2(
        wrap_relative[3], wrap_relative[0]
    ))
    wrap_error_deg = abs(wrap_yaw_deg + 5.4)
    if wrap_error_deg > 0.05:
        raise AssertionError(f"timestamp wrap history error {wrap_error_deg}")
    results["gyro_only_relative_rotation"] = {
        **steady_errors,
        "interpolation_error_deg": interpolation_error_deg,
        "acceleration_error_deg": acceleration_error_deg,
        "reversal_error_deg": abs(reversal_yaw_deg),
        "combined_axis_error_deg": combined_error_deg,
        "timestamp_wrap_error_deg": wrap_error_deg,
    }

    body_to_camera = [math.sqrt(0.5), -math.sqrt(0.5), 0.0, 0.0]
    delay_errors: dict[str, float] = {}
    baseline_errors: dict[str, float] = {}
    vision_history = build_gyro_history(
        5000, [[0.0, 0.0, 90.0]] * 60, 0.002, [0.0, 0.0, 90.0]
    )
    for interval_ms in (20, 50, 100):
        body_relative = query_gyro_history(
            vision_history, 5120 - interval_ms, 5120
        )
        camera_relative = camera_relative_rotation(
            body_relative, body_to_camera
        )
        ray_now = rotate_vector(camera_relative, [0.0, 0.0, 1.0])
        yaw_error_deg = math.degrees(math.atan2(ray_now[0], ray_now[2]))
        expected_deg = -0.09 * interval_ms
        delay_errors[f"{interval_ms}ms_error_deg"] = abs(
            yaw_error_deg - expected_deg
        )
        baseline_errors[f"{interval_ms}ms_baseline_error_deg"] = abs(
            expected_deg
        )
        if delay_errors[f"{interval_ms}ms_error_deg"] > 0.20:
            raise AssertionError(
                f"vision delay compensation error {interval_ms} ms: "
                f"{delay_errors[f'{interval_ms}ms_error_deg']}"
            )

    pitch_history = build_gyro_history(
        6000, [[45.0, 0.0, 0.0]] * 50, 0.002, [45.0, 0.0, 0.0]
    )
    pitch_body_relative = query_gyro_history(pitch_history, 6000, 6100)
    pitch_camera_relative = camera_relative_rotation(
        pitch_body_relative, body_to_camera
    )
    pitch_ray = rotate_vector(pitch_camera_relative, [0.0, 0.0, 1.0])
    pitch_error_deg = math.degrees(math.atan2(pitch_ray[1], pitch_ray[2]))
    pitch_axis_error_deg = abs(pitch_error_deg - 4.5)
    if pitch_axis_error_deg > 0.20:
        raise AssertionError(
            f"vision pitch mounting error {pitch_axis_error_deg}"
        )
    results["vision_delay_compensation"] = {
        **delay_errors,
        **baseline_errors,
        "pitch_axis_error_deg": pitch_axis_error_deg,
    }
    return results


def analyze_capture(path: Path, sample_period_s: float) -> dict[str, object]:
    rows: list[list[float]] = []
    invalid_lines = 0
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            values = [float(field) for field in line.split(",")]
        except ValueError:
            invalid_lines += 1
            continue
        if len(values) == 6:
            rows.append(values)
        else:
            invalid_lines += 1
    if not rows:
        raise ValueError(f"no six-column samples in {path}")
    columns = list(zip(*rows))
    means = [statistics.fmean(column) for column in columns]
    standard_deviations = [statistics.stdev(column) for column in columns]
    outliers = sum(
        1
        for row in rows
        if abs(vector_norm(row[:3]) - GRAVITY_MG) > 50.0 or vector_norm(row[3:]) > 20.0
    )
    raw_integral_deg = [
        sum(row[axis] for row in rows) * sample_period_s for axis in range(3, 6)
    ]
    return {
        "valid_samples": len(rows),
        "invalid_or_log_lines": invalid_lines,
        "duration_s_assuming_output_period": len(rows) * sample_period_s,
        "column_mean": means,
        "column_stddev": standard_deviations,
        "outlier_samples": outliers,
        "raw_gyro_integral_deg": raw_integral_deg,
        "warning": "The capture is a 20 Hz latest-value stream without per-frame timestamps, not a 500 Hz motion trajectory.",
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, help="mixed CSV/log BMI088 capture")
    parser.add_argument("--sample-period", type=float, default=0.05)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    report: dict[str, object] = {}
    if args.data is not None:
        report["capture"] = analyze_capture(args.data, args.sample_period)
    if args.self_test or args.data is None:
        report["self_tests"] = run_self_tests()
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
