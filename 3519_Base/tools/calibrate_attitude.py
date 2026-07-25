#!/usr/bin/env python3
"""Fit BMI088 temperature priors and gyro scale from VOFA telemetry."""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from typing import Any


CHANNEL_COUNT = 10
ACCEL_SLICE = slice(0, 3)
GYRO_START = 3
YAW_INDEX = 8
TEMPERATURE_INDEX = 9
WINDOW_SECONDS = 0.5
MIN_PRIOR_SPAN_C = 3.0
HIGH_CONFIDENCE_SPAN_C = 5.0
MAX_SLOPE_DPS_PER_C = 0.5
MAX_TEMPERATURE_RMSE_DPS = 0.2
MIN_SCALE = 0.8
MAX_SCALE = 1.2
MAX_DIRECTION_SCALE_DELTA = 0.02


def vector_norm(values: list[float]) -> float:
    return math.sqrt(sum(value * value for value in values))


def wrap_degrees(angle_deg: float) -> float:
    return ((angle_deg + 180.0) % 360.0) - 180.0


def load_csv(path: Path) -> list[list[float]]:
    rows: list[list[float]] = []
    with path.open("r", encoding="utf-8-sig", errors="replace", newline="") as stream:
        for fields in csv.reader(stream):
            try:
                numeric = [float(field.strip()) for field in fields if field.strip()]
            except ValueError:
                continue
            if len(numeric) >= CHANNEL_COUNT:
                rows.append(numeric[-CHANNEL_COUNT:])
    if not rows:
        raise ValueError(f"no {CHANNEL_COUNT}-channel numeric rows in {path}")
    return rows


def segment_rows(
    rows: list[list[float]], segment: dict[str, Any], sample_rate_hz: float
) -> list[list[float]]:
    start_s = float(segment["start_s"])
    end_s = float(segment["end_s"])
    if start_s < 0.0 or end_s <= start_s:
        raise ValueError(f"invalid segment range {start_s}..{end_s}")
    start = max(0, int(round(start_s * sample_rate_hz)))
    end = min(len(rows), int(round(end_s * sample_rate_hz)))
    if end <= start:
        raise ValueError(f"segment {start_s}..{end_s} contains no samples")
    return rows[start:end]


def mean_channels(rows: list[list[float]]) -> list[float]:
    return [statistics.fmean(row[index] for row in rows) for index in range(CHANNEL_COUNT)]


def collect_stationary_windows(
    rows: list[list[float]], segments: list[dict[str, Any]], sample_rate_hz: float
) -> list[list[float]]:
    window_size = max(1, int(round(WINDOW_SECONDS * sample_rate_hz)))
    windows: list[list[float]] = []
    for segment in segments:
        samples = segment_rows(rows, segment, sample_rate_hz)
        for start in range(0, len(samples) - window_size + 1, window_size):
            window = mean_channels(samples[start : start + window_size])
            accel_norm = vector_norm(window[ACCEL_SLICE])
            gyro_norm = vector_norm(window[GYRO_START : GYRO_START + 3])
            if 900.0 <= accel_norm <= 1100.0 and gyro_norm < 5.0:
                windows.append(window)
    if len(windows) < 6:
        raise ValueError("fewer than six valid stationary 0.5 s windows")
    return windows


def linear_fit(points: list[tuple[float, float]]) -> dict[str, float]:
    mean_x = statistics.fmean(point[0] for point in points)
    mean_y = statistics.fmean(point[1] for point in points)
    denominator = sum((x - mean_x) ** 2 for x, _ in points)
    slope = 0.0 if denominator <= 1.0e-12 else sum(
        (x - mean_x) * (y - mean_y) for x, y in points
    ) / denominator
    residuals = [y - (mean_y + slope * (x - mean_x)) for x, y in points]
    rmse = math.sqrt(statistics.fmean(value * value for value in residuals))
    return {"reference_c": mean_x, "bias_dps": mean_y, "slope_dps_per_c": slope,
            "rmse_dps": rmse}


def robust_linear_fit(points: list[tuple[float, float]]) -> dict[str, float]:
    initial = linear_fit(points)
    residuals = [
        y - (initial["bias_dps"] + initial["slope_dps_per_c"]
             * (x - initial["reference_c"]))
        for x, y in points
    ]
    median_residual = statistics.median(residuals)
    mad = statistics.median(abs(value - median_residual) for value in residuals)
    threshold = max(0.02, 3.0 * 1.4826 * mad)
    filtered = [
        point for point, residual in zip(points, residuals)
        if abs(residual - median_residual) <= threshold
    ]
    result = linear_fit(filtered if len(filtered) >= 6 else points)
    result["sample_count"] = float(len(filtered if len(filtered) >= 6 else points))
    return result


def fit_temperature(windows: list[list[float]]) -> dict[str, Any]:
    temperatures = [row[TEMPERATURE_INDEX] for row in windows]
    axes = []
    for axis in range(3):
        points = [(row[TEMPERATURE_INDEX], row[GYRO_START + axis]) for row in windows]
        axes.append(robust_linear_fit(points))
    span_c = max(temperatures) - min(temperatures)
    slopes_valid = all(
        abs(axis["slope_dps_per_c"]) <= MAX_SLOPE_DPS_PER_C for axis in axes
    )
    residuals_valid = all(axis["rmse_dps"] <= MAX_TEMPERATURE_RMSE_DPS for axis in axes)
    prior_ready = span_c >= MIN_PRIOR_SPAN_C and slopes_valid and residuals_valid
    confidence = "high" if span_c >= HIGH_CONFIDENCE_SPAN_C else (
        "medium" if prior_ready else "insufficient"
    )
    return {
        "window_count": len(windows),
        "temperature_min_c": min(temperatures),
        "temperature_max_c": max(temperatures),
        "temperature_span_c": span_c,
        "prior_ready": prior_ready,
        "confidence": confidence,
        "axes": axes,
    }


def predict_bias(temperature_fit: dict[str, Any], axis: int, temperature_c: float) -> float:
    model = temperature_fit["axes"][axis]
    slope = model["slope_dps_per_c"] if temperature_fit["prior_ready"] else 0.0
    return model["bias_dps"] + slope * (temperature_c - model["reference_c"])


def fit_scale_value(points: list[dict[str, float]]) -> float:
    denominator = sum(point["corrected_measured_dps"] ** 2 for point in points)
    if denominator <= 1.0e-12:
        return 1.0
    return sum(
        point["corrected_measured_dps"] * point["reference_dps"]
        for point in points
    ) / denominator


def fit_scales(
    rows: list[list[float]], segments: list[dict[str, Any]],
    sample_rate_hz: float, temperature_fit: dict[str, Any]
) -> dict[str, Any]:
    points: list[list[dict[str, float]]] = [[], [], []]
    for segment in segments:
        axis_name = str(segment["axis"]).lower()
        if axis_name not in "xyz":
            raise ValueError(f"invalid rate axis {axis_name}")
        axis = "xyz".index(axis_name)
        samples = segment_rows(rows, segment, sample_rate_hz)
        mean = mean_channels(samples)
        reference = float(segment["reference_dps"])
        bias = predict_bias(temperature_fit, axis, mean[TEMPERATURE_INDEX])
        points[axis].append({
            "reference_dps": reference,
            "corrected_measured_dps": mean[GYRO_START + axis] - bias,
            "temperature_c": mean[TEMPERATURE_INDEX],
        })
    results = []
    for axis_points in points:
        references = [point["reference_dps"] for point in axis_points]
        measured = [point["corrected_measured_dps"] for point in axis_points]
        scale = fit_scale_value(axis_points)
        errors = [scale * value - reference for value, reference in zip(measured, references)]
        rmse = math.sqrt(statistics.fmean(error * error for error in errors)) if errors else 0.0
        positive = [point for point in axis_points if point["reference_dps"] > 0.0]
        negative = [point for point in axis_points if point["reference_dps"] < 0.0]
        positive_scale = fit_scale_value(positive)
        negative_scale = fit_scale_value(negative)
        direction_delta = abs(positive_scale - negative_scale)
        magnitudes = {round(abs(value), 3) for value in references if value != 0.0}
        directions_ok = bool(positive) and bool(negative)
        rmse_limit = max(1.0, 0.02 * max((abs(value) for value in references), default=0.0))
        ready = (len(axis_points) >= 4 and directions_ok and len(magnitudes) >= 2
                 and MIN_SCALE <= scale <= MAX_SCALE and rmse <= rmse_limit
                 and direction_delta <= MAX_DIRECTION_SCALE_DELTA)
        results.append({"scale": scale, "rmse_dps": rmse, "ready": ready,
                        "positive_scale": positive_scale,
                        "negative_scale": negative_scale,
                        "direction_scale_delta": direction_delta,
                        "run_count": len(axis_points), "runs": axis_points})
    return {"axes": results}


def unwrap_delta(values: list[float]) -> float:
    return sum(wrap_degrees(current - previous) for previous, current in zip(values, values[1:]))


def validate_turns(
    rows: list[list[float]], segments: list[dict[str, Any]],
    sample_rate_hz: float, scales: dict[str, Any]
) -> list[dict[str, Any]]:
    reports = []
    for segment in segments:
        axis_name = str(segment["axis"]).lower()
        reference_angle = float(segment["reference_turns"]) * 360.0
        start = max(0, int(round(float(segment["start_s"]) * sample_rate_hz)) - 1)
        end = min(len(rows), int(round(float(segment["end_s"]) * sample_rate_hz)))
        samples = rows[start:end]
        if len(samples) < 2:
            raise ValueError("validation segment needs at least two samples")
        if axis_name != "z":
            reports.append({"axis": axis_name, "supported": False,
                            "reason": "multi-turn Euler validation is limited to yaw/z"})
            continue
        observed = unwrap_delta([row[YAW_INDEX] for row in samples])
        scale = scales["axes"][2]["scale"] if scales["axes"][2]["ready"] else 1.0
        corrected = observed * scale
        reports.append({
            "axis": axis_name,
            "supported": True,
            "reference_angle_deg": reference_angle,
            "observed_angle_deg": observed,
            "candidate_corrected_angle_deg": corrected,
            "observed_error_deg": observed - reference_angle,
            "candidate_error_deg": corrected - reference_angle,
        })
    return reports


def config_macros(temperature: dict[str, Any], scales: dict[str, Any]) -> list[str]:
    prior_enabled = 1 if temperature["prior_ready"] else 0
    values = [f"#define ATTITUDE_TEMP_PRIOR_ENABLED {prior_enabled}U"]
    values.append(f"#define ATTITUDE_TEMP_PRIOR_MIN_C {temperature['temperature_min_c']:.6f}f")
    values.append(f"#define ATTITUDE_TEMP_PRIOR_MAX_C {temperature['temperature_max_c']:.6f}f")
    for name, axis in zip("XYZ", temperature["axes"]):
        slope = axis["slope_dps_per_c"] if prior_enabled else 0.0
        values.append(f"#define ATTITUDE_TEMP_PRIOR_SLOPE_{name}_DPS_PER_C {slope:.9f}f")
    for name, axis in zip("XYZ", scales["axes"]):
        scale = axis["scale"] if axis["ready"] else 1.0
        values.append(f"#define ATTITUDE_GYRO_SCALE_{name} {scale:.9f}f")
    return values


def calibrate(rows: list[list[float]], plan: dict[str, Any]) -> dict[str, Any]:
    sample_rate_hz = float(plan.get("sample_rate_hz", 20.0))
    if sample_rate_hz <= 0.0:
        raise ValueError("sample_rate_hz must be positive")
    windows = collect_stationary_windows(
        rows, list(plan.get("stationary_segments", [])), sample_rate_hz
    )
    temperature = fit_temperature(windows)
    scales = fit_scales(
        rows, list(plan.get("rate_segments", [])), sample_rate_hz, temperature
    )
    validations = validate_turns(
        rows, list(plan.get("validation_segments", [])), sample_rate_hz, scales
    )
    return {"sample_rate_hz": sample_rate_hz, "temperature": temperature,
            "gyro_scale": scales, "turn_validation": validations,
            "config_macros": config_macros(temperature, scales)}


def synthetic_case() -> tuple[list[list[float]], dict[str, Any], list[float], list[float]]:
    rate = 20.0
    slopes = [0.03, -0.04, 0.08]
    scales = [1.012, 0.991, 1.025]
    biases = [0.2, -0.15, 0.3]
    rows: list[list[float]] = []
    plan: dict[str, Any] = {"sample_rate_hz": rate, "stationary_segments": [],
                            "rate_segments": [], "validation_segments": []}

    def append(duration_s: float, temperature_at, gyro_at, yaw_rate: float = 0.0) -> None:
        yaw = rows[-1][YAW_INDEX] if rows else 0.0
        for index in range(round(duration_s * rate)):
            time_s = index / rate
            temperature = temperature_at(time_s)
            gyro = gyro_at(time_s, temperature)
            yaw = wrap_degrees(yaw + yaw_rate / rate)
            rows.append([0.0, 0.0, 1000.0, *gyro, 0.0, 0.0, yaw, temperature])

    for start_temp, end_temp in [(20.0, 24.0), (28.0, 32.0), (36.0, 40.0)]:
        start_s = len(rows) / rate
        append(15.0, lambda t, a=start_temp, b=end_temp: a + (b - a) * t / 15.0,
               lambda t, temp: [biases[a] + slopes[a] * (temp - 30.0)
                                + 0.005 * math.sin((a + 3.0) * t) for a in range(3)])
        plan["stationary_segments"].append({"start_s": start_s, "end_s": len(rows) / rate})
    for axis in range(3):
        for reference in (-180.0, -90.0, 90.0, 180.0):
            start_s = len(rows) / rate
            append(5.0, lambda _t: 31.0,
                   lambda _t, temp, a=axis, ref=reference: [
                       biases[i] + slopes[i] * (temp - 30.0)
                       + (ref / scales[i] if i == a else 0.0) for i in range(3)
                   ])
            plan["rate_segments"].append({"start_s": start_s,
                "end_s": len(rows) / rate, "axis": "xyz"[axis],
                "reference_dps": reference})
    start_s = len(rows) / rate
    reference_rate = 180.0
    append(20.0, lambda _t: 32.0,
           lambda _t, temp: [biases[0] + slopes[0] * (temp - 30.0),
                             biases[1] + slopes[1] * (temp - 30.0),
                             biases[2] + slopes[2] * (temp - 30.0)
                             + reference_rate / scales[2]],
           reference_rate / scales[2])
    plan["validation_segments"].append({"start_s": start_s,
        "end_s": len(rows) / rate, "axis": "z", "reference_turns": 10.0})
    return rows, plan, slopes, scales


def self_test() -> dict[str, Any]:
    rows, plan, expected_slopes, expected_scales = synthetic_case()
    report = calibrate(rows, plan)
    fitted_slopes = [axis["slope_dps_per_c"] for axis in report["temperature"]["axes"]]
    fitted_scales = [axis["scale"] for axis in report["gyro_scale"]["axes"]]
    if max(abs(a - b) for a, b in zip(fitted_slopes, expected_slopes)) > 0.003:
        raise AssertionError(f"temperature slope recovery failed: {fitted_slopes}")
    if max(abs(a - b) for a, b in zip(fitted_scales, expected_scales)) > 0.003:
        raise AssertionError(f"gyro scale recovery failed: {fitted_scales}")
    if abs(report["turn_validation"][0]["candidate_error_deg"]) > 1.0:
        raise AssertionError(f"turn correction failed: {report['turn_validation']}")
    low_span_windows = []
    for index in range(12):
        temperature = 25.0 + (index / 20.0)
        low_span_windows.append([
            0.0, 0.0, 1000.0,
            0.2 + expected_slopes[0] * (temperature - 25.0),
            -0.15 + expected_slopes[1] * (temperature - 25.0),
            0.3 + expected_slopes[2] * (temperature - 25.0),
            0.0, 0.0, 0.0, temperature,
        ])
    low_span = fit_temperature(low_span_windows)
    if low_span["prior_ready"]:
        raise AssertionError("low temperature span must not enable a prior")
    return {"fitted_slopes": fitted_slopes, "fitted_scales": fitted_scales,
            "turn_validation": report["turn_validation"],
            "low_span_confidence": low_span["confidence"]}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", type=Path, help="VOFA CSV with the last 10 numeric columns")
    parser.add_argument("--plan", type=Path, help="JSON segment plan")
    parser.add_argument("--output", type=Path, help="optional JSON report path")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        report: dict[str, Any] = {"self_test": self_test()}
    else:
        if args.csv is None or args.plan is None:
            parser.error("--csv and --plan are required unless --self-test is used")
        rows = load_csv(args.csv)
        plan = json.loads(args.plan.read_text(encoding="utf-8"))
        report = calibrate(rows, plan)
    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if args.output is not None:
        args.output.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
