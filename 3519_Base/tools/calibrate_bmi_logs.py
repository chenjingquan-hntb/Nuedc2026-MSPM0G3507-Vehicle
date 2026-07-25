#!/usr/bin/env python3
"""Calibrate BMI088 temperature drift and yaw scale from JustFloat hex logs."""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Any


CHANNEL_COUNT = 10
DIAGNOSTIC_CHANNEL_COUNT = 26
ACCEPTED_CHANNEL_COUNTS = (CHANNEL_COUNT, DIAGNOSTIC_CHANNEL_COUNT)
GYRO_START = 3
YAW_INDEX = 8
TEMPERATURE_INDEX = 9
JUSTFLOAT_TAIL = b"\x00\x00\x80\x7f"
HEX_BYTE_PATTERN = re.compile(r"(?i)(?<![0-9A-F])([0-9A-F]{2})(?![0-9A-F])")
MOTOR_FILE_PATTERN = re.compile(
    r"^(?P<rpm>\d+)rpm(?P<direction>[\u6b63\u53cd])(?P<trial>[12])"
)
POSITIVE_DIRECTION = "\u6b63"
MIN_TEMPERATURE_SPAN_C = 3.0
MAX_TEMPERATURE_SLOPE_DPS_PER_C = 0.5
MIN_TEMPERATURE_CV_GAIN = 0.05
MIN_SCALE = 0.8
MAX_SCALE = 1.2
MAX_DIRECTION_SCALE_DELTA = 0.02
MAX_SCALE_VALIDATION_RMSE_DEG = 2.0
MAX_SCALE_VALIDATION_ERROR_DEG = 3.0


@dataclass
class DecodedLog:
    path: Path
    rows: list[list[float]]
    received_bytes: int
    tail_count: int
    rejected_payloads: int
    rejected_rows: int
    accel_outlier_frames: int
    channel_counts: dict[int, int]


def decode_text(raw: bytes) -> str:
    for encoding in ("utf-8-sig", "gb18030", "utf-16"):
        try:
            return raw.decode(encoding)
        except UnicodeDecodeError:
            continue
    return raw.decode("utf-8", errors="replace")


def extract_hex_bytes(text: str) -> bytearray:
    data = bytearray()
    for line in text.splitlines():
        rx_index = line.upper().find("RX")
        if rx_index >= 0:
            source = line[rx_index + 2 :]
        elif "[" in line and "]" in line:
            continue
        else:
            source = line
        data.extend(int(token, 16) for token in HEX_BYTE_PATTERN.findall(source))
    return data


def row_is_plausible(row: tuple[float, ...]) -> bool:
    if not all(math.isfinite(value) for value in row):
        return False
    gyro_norm = math.sqrt(sum(row[index] ** 2 for index in range(3, 6)))
    return (
        all(abs(row[index]) <= 30000.0 for index in range(3))
        and gyro_norm <= 2500.0
        and all(abs(row[index]) <= 720.0 for index in range(6, 9))
        and -40.0 <= row[TEMPERATURE_INDEX] <= 85.0
    )


def decode_log(path: Path) -> DecodedLog:
    data = extract_hex_bytes(decode_text(path.read_bytes()))
    rows: list[list[float]] = []
    rejected_payloads = 0
    rejected_rows = 0
    accel_outlier_frames = 0
    channel_counts: dict[int, int] = {}
    tail_count = 0
    previous_tail = -len(JUSTFLOAT_TAIL)
    search_start = 0
    while True:
        tail_index = data.find(JUSTFLOAT_TAIL, search_start)
        if tail_index < 0:
            break
        tail_count += 1
        payload = bytes(data[previous_tail + len(JUSTFLOAT_TAIL) : tail_index])
        previous_tail = tail_index
        search_start = tail_index + len(JUSTFLOAT_TAIL)
        if (len(payload) % 4) != 0:
            rejected_payloads += 1
            continue
        channel_count = len(payload) // 4
        if channel_count not in ACCEPTED_CHANNEL_COUNTS:
            rejected_payloads += 1
            continue
        row = struct.unpack(f"<{channel_count}f", payload)
        if row_is_plausible(row):
            accel_norm = math.sqrt(sum(row[index] ** 2 for index in range(3)))
            if not 400.0 <= accel_norm <= 2500.0:
                accel_outlier_frames += 1
            rows.append(list(row))
            channel_counts[channel_count] = channel_counts.get(channel_count, 0) + 1
        else:
            rejected_rows += 1
    if not rows:
        raise ValueError(f"no valid JustFloat frames in {path}")
    return DecodedLog(
        path=path,
        rows=rows,
        received_bytes=len(data),
        tail_count=tail_count,
        rejected_payloads=rejected_payloads,
        rejected_rows=rejected_rows,
        accel_outlier_frames=accel_outlier_frames,
        channel_counts=channel_counts,
    )


def mean_channels(rows: list[list[float]]) -> list[float]:
    return [statistics.fmean(row[index] for row in rows) for index in range(CHANNEL_COUNT)]


def unwrap_delta(values: list[float]) -> float:
    return sum(
        ((current - previous + 180.0) % 360.0) - 180.0
        for previous, current in zip(values, values[1:])
    )


def stationary_windows(
    log: DecodedLog, sample_rate_hz: float, window_seconds: float
) -> list[list[float]]:
    trim = max(1, int(round(len(log.rows) * 0.1)))
    rows = log.rows[trim:-trim] if len(log.rows) > 2 * trim else log.rows
    window_size = max(1, int(round(sample_rate_hz * window_seconds)))
    windows: list[list[float]] = []
    for start in range(0, len(rows) - window_size + 1, window_size):
        window = mean_channels(rows[start : start + window_size])
        accel_norm = math.sqrt(sum(window[index] ** 2 for index in range(3)))
        gyro_norm = math.sqrt(sum(window[index] ** 2 for index in range(3, 6)))
        if 900.0 <= accel_norm <= 1100.0 and gyro_norm < 5.0:
            windows.append(window)
    return windows


def fit_centered_slope(
    run_windows: list[tuple[str, list[list[float]]]], axis: int
) -> tuple[float, float, float]:
    points: list[tuple[float, float]] = []
    for _, windows in run_windows:
        mean_temperature = statistics.fmean(row[TEMPERATURE_INDEX] for row in windows)
        mean_gyro = statistics.fmean(row[GYRO_START + axis] for row in windows)
        points.extend(
            (row[TEMPERATURE_INDEX] - mean_temperature,
             row[GYRO_START + axis] - mean_gyro)
            for row in windows
        )
    denominator = sum(temperature * temperature for temperature, _ in points)
    slope = 0.0 if denominator <= 1.0e-12 else sum(
        temperature * gyro for temperature, gyro in points
    ) / denominator
    baseline_rmse = math.sqrt(statistics.fmean(gyro * gyro for _, gyro in points))
    corrected_rmse = math.sqrt(statistics.fmean(
        (gyro - slope * temperature) ** 2 for temperature, gyro in points
    ))
    return slope, baseline_rmse, corrected_rmse


def temperature_cross_validation(
    run_windows: list[tuple[str, list[list[float]]]], axis: int
) -> dict[str, float]:
    baseline_errors: list[float] = []
    corrected_errors: list[float] = []
    slopes: list[float] = []
    for index, (_, windows) in enumerate(run_windows):
        training = run_windows[:index] + run_windows[index + 1 :]
        slope, _, _ = fit_centered_slope(training, axis)
        slopes.append(slope)
        mean_temperature = statistics.fmean(row[TEMPERATURE_INDEX] for row in windows)
        mean_gyro = statistics.fmean(row[GYRO_START + axis] for row in windows)
        for row in windows:
            temperature = row[TEMPERATURE_INDEX] - mean_temperature
            gyro = row[GYRO_START + axis] - mean_gyro
            baseline_errors.append(gyro)
            corrected_errors.append(gyro - slope * temperature)
    baseline_rmse = math.sqrt(statistics.fmean(value * value for value in baseline_errors))
    corrected_rmse = math.sqrt(statistics.fmean(value * value for value in corrected_errors))
    gain = 0.0 if baseline_rmse <= 1.0e-12 else 1.0 - corrected_rmse / baseline_rmse
    return {
        "baseline_rmse_dps": baseline_rmse,
        "corrected_rmse_dps": corrected_rmse,
        "gain": gain,
        "slope_min_dps_per_c": min(slopes),
        "slope_max_dps_per_c": max(slopes),
    }


def fit_temperature(
    logs: list[DecodedLog], sample_rate_hz: float, window_seconds: float
) -> dict[str, Any]:
    run_windows = [
        (log.path.name, stationary_windows(log, sample_rate_hz, window_seconds))
        for log in logs
    ]
    run_windows = [(name, windows) for name, windows in run_windows if len(windows) >= 3]
    if len(run_windows) < 3:
        raise ValueError("fewer than three stationary runs with valid windows")
    temperatures = [
        row[TEMPERATURE_INDEX] for _, windows in run_windows for row in windows
    ]
    axes = []
    for axis in range(3):
        slope, baseline_rmse, corrected_rmse = fit_centered_slope(run_windows, axis)
        cross_validation = temperature_cross_validation(run_windows, axis)
        ready = (
            abs(slope) <= MAX_TEMPERATURE_SLOPE_DPS_PER_C
            and cross_validation["gain"] >= MIN_TEMPERATURE_CV_GAIN
        )
        axes.append({
            "slope_dps_per_c": slope,
            "fit_baseline_rmse_dps": baseline_rmse,
            "fit_corrected_rmse_dps": corrected_rmse,
            "cross_validation": cross_validation,
            "ready": ready,
        })
    span_c = max(temperatures) - min(temperatures)
    prior_ready = span_c >= MIN_TEMPERATURE_SPAN_C and any(axis["ready"] for axis in axes)
    return {
        "run_count": len(run_windows),
        "window_count": sum(len(windows) for _, windows in run_windows),
        "window_seconds": window_seconds,
        "temperature_min_c": min(temperatures),
        "temperature_max_c": max(temperatures),
        "temperature_span_c": span_c,
        "prior_ready": prior_ready,
        "axes": axes,
        "runs": [
            {
                "file": name,
                "window_count": len(windows),
                "temperature_span_c": max(row[TEMPERATURE_INDEX] for row in windows)
                - min(row[TEMPERATURE_INDEX] for row in windows),
            }
            for name, windows in run_windows
        ],
    }


def motor_run_report(log: DecodedLog, turns_per_run: float) -> dict[str, Any]:
    match = MOTOR_FILE_PATTERN.match(log.path.name)
    if match is None:
        raise ValueError(f"cannot classify motor log {log.path.name}")
    direction = 1.0 if match.group("direction") == POSITIVE_DIRECTION else -1.0
    reference_angle = direction * turns_per_run * 360.0
    observed_angle = unwrap_delta([row[YAW_INDEX] for row in log.rows])
    scale = reference_angle / observed_angle
    return {
        "file": log.path.name,
        "rpm": int(match.group("rpm")),
        "direction": "positive" if direction > 0.0 else "negative",
        "trial": int(match.group("trial")),
        "sample_count": len(log.rows),
        "reference_angle_deg": reference_angle,
        "observed_angle_deg": observed_angle,
        "raw_error_deg": observed_angle - reference_angle,
        "individual_scale": scale,
    }


def least_squares_scale(runs: list[dict[str, Any]]) -> float:
    denominator = sum(run["observed_angle_deg"] ** 2 for run in runs)
    return sum(
        run["observed_angle_deg"] * run["reference_angle_deg"] for run in runs
    ) / denominator


def apply_scale(runs: list[dict[str, Any]], scale: float) -> dict[str, Any]:
    errors = []
    reports = []
    for run in runs:
        corrected = run["observed_angle_deg"] * scale
        error = corrected - run["reference_angle_deg"]
        errors.append(error)
        reports.append({**run, "candidate_corrected_angle_deg": corrected,
                        "candidate_error_deg": error})
    return {
        "run_count": len(runs),
        "rmse_deg": math.sqrt(statistics.fmean(error * error for error in errors)),
        "mean_abs_error_deg": statistics.fmean(abs(error) for error in errors),
        "max_abs_error_deg": max(abs(error) for error in errors),
        "runs": reports,
    }


def fit_yaw_scale(
    logs: list[DecodedLog], turns_per_run: float, min_scale_rpm: int
) -> dict[str, Any]:
    runs = [motor_run_report(log, turns_per_run) for log in logs]
    training = [
        run for run in runs if run["trial"] == 1 and run["rpm"] >= min_scale_rpm
    ]
    validation = [
        run for run in runs if run["trial"] == 2 and run["rpm"] >= min_scale_rpm
    ]
    diagnostics = [run for run in runs if run["rpm"] < min_scale_rpm]
    scale = least_squares_scale(training)
    positive_scale = least_squares_scale(
        [run for run in training if run["direction"] == "positive"]
    )
    negative_scale = least_squares_scale(
        [run for run in training if run["direction"] == "negative"]
    )
    training_report = apply_scale(training, scale)
    validation_report = apply_scale(validation, scale)
    direction_delta = abs(positive_scale - negative_scale)
    speeds = {run["rpm"] for run in training}
    ready = (
        len(training) >= 4
        and len(validation) >= 4
        and len(speeds) >= 2
        and MIN_SCALE <= scale <= MAX_SCALE
        and direction_delta <= MAX_DIRECTION_SCALE_DELTA
        and validation_report["rmse_deg"] <= MAX_SCALE_VALIDATION_RMSE_DEG
        and validation_report["max_abs_error_deg"] <= MAX_SCALE_VALIDATION_ERROR_DEG
    )
    return {
        "candidate_scale": scale,
        "ready": ready,
        "minimum_fit_rpm": min_scale_rpm,
        "positive_scale": positive_scale,
        "negative_scale": negative_scale,
        "direction_scale_delta": direction_delta,
        "training": training_report,
        "validation": validation_report,
        "low_speed_diagnostics": apply_scale(diagnostics, scale),
    }


def config_macros(temperature: dict[str, Any], yaw_scale: dict[str, Any]) -> list[str]:
    prior_enabled = 1 if temperature["prior_ready"] else 0
    macros = [f"#define ATTITUDE_TEMP_PRIOR_ENABLED {prior_enabled}U"]
    macros.append(
        f"#define ATTITUDE_TEMP_PRIOR_MIN_C {temperature['temperature_min_c']:.6f}f"
    )
    macros.append(
        f"#define ATTITUDE_TEMP_PRIOR_MAX_C {temperature['temperature_max_c']:.6f}f"
    )
    for name, axis in zip("XYZ", temperature["axes"]):
        slope = axis["slope_dps_per_c"] if prior_enabled and axis["ready"] else 0.0
        macros.append(
            f"#define ATTITUDE_TEMP_PRIOR_SLOPE_{name}_DPS_PER_C {slope:.9f}f"
        )
    scale = yaw_scale["candidate_scale"] if yaw_scale["ready"] else 1.0
    macros.extend([
        "#define ATTITUDE_GYRO_SCALE_X 1.000000000f",
        "#define ATTITUDE_GYRO_SCALE_Y 1.000000000f",
        f"#define ATTITUDE_GYRO_SCALE_Z {scale:.9f}f",
    ])
    return macros


def calibrate_directory(
    directory: Path, sample_rate_hz: float, window_seconds: float,
    turns_per_run: float, min_scale_rpm: int
) -> dict[str, Any]:
    decoded = [decode_log(path) for path in sorted(directory.glob("*.txt"))]
    stationary = [log for log in decoded if "rpm" not in log.path.name.lower()]
    motor = [log for log in decoded if "rpm" in log.path.name.lower()]
    if not stationary or not motor:
        raise ValueError("log directory must contain stationary and motor files")
    temperature = fit_temperature(stationary, sample_rate_hz, window_seconds)
    yaw_scale = fit_yaw_scale(motor, turns_per_run, min_scale_rpm)
    return {
        "input_directory": str(directory),
        "sample_rate_hz": sample_rate_hz,
        "decoded_files": [
            {
                "file": log.path.name,
                "valid_frames": len(log.rows),
                "received_bytes": log.received_bytes,
                "tail_count": log.tail_count,
                "rejected_payloads": log.rejected_payloads,
                "rejected_rows": log.rejected_rows,
                "accel_outlier_frames": log.accel_outlier_frames,
                "channel_counts": log.channel_counts,
            }
            for log in decoded
        ],
        "temperature": temperature,
        "yaw_scale": yaw_scale,
        "config_macros": config_macros(temperature, yaw_scale),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--log-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--sample-rate-hz", type=float, default=20.0)
    parser.add_argument("--stationary-window-seconds", type=float, default=5.0)
    parser.add_argument("--turns-per-run", type=float, default=3.0)
    parser.add_argument("--min-scale-rpm", type=int, default=30)
    args = parser.parse_args()
    if args.sample_rate_hz <= 0.0 or args.stationary_window_seconds <= 0.0:
        parser.error("sample rate and stationary window must be positive")
    report = calibrate_directory(
        args.log_dir, args.sample_rate_hz, args.stationary_window_seconds,
        args.turns_per_run, args.min_scale_rpm
    )
    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if args.output is not None:
        args.output.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
