#!/usr/bin/env python3
"""Conservative offline analyzer for the T9.2 two-phone field-link test.

CSV inputs are raw evidence exports. The tool never estimates missing timestamps,
RSSI values, connection states, or command acceptance results.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Iterable


class EvidenceError(ValueError):
    """Raised when an evidence CSV is malformed or internally inconsistent."""


def _read_csv(path: str | Path, required: set[str]) -> list[dict[str, str]]:
    with Path(path).open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        fields = set(reader.fieldnames or [])
        missing = required - fields
        if missing:
            raise EvidenceError(
                f"{path}: missing CSV columns: {', '.join(sorted(missing))}"
            )
        rows = []
        for line_number, row in enumerate(reader, start=2):
            if not row or all(value is None or not value.strip() for value in row.values()):
                continue
            row["__line__"] = str(line_number)
            rows.append(row)
        return rows


def _text(row: dict[str, str], name: str, source: str) -> str:
    value = (row.get(name) or "").strip()
    if not value:
        raise EvidenceError(f"{source}:{row.get('__line__', '?')}: empty {name}")
    return value


def _number(row: dict[str, str], name: str, source: str, *, optional: bool = False) -> float | None:
    raw = (row.get(name) or "").strip()
    if not raw and optional:
        return None
    if not raw:
        raise EvidenceError(f"{source}:{row.get('__line__', '?')}: empty {name}")
    try:
        value = float(raw)
    except ValueError as exc:
        raise EvidenceError(
            f"{source}:{row.get('__line__', '?')}: {name} is not numeric: {raw!r}"
        ) from exc
    if not math.isfinite(value):
        raise EvidenceError(f"{source}:{row.get('__line__', '?')}: {name} is not finite")
    return value


def _boolean(row: dict[str, str], name: str, source: str) -> bool:
    raw = _text(row, name, source).lower()
    if raw in {"1", "true", "yes", "y"}:
        return True
    if raw in {"0", "false", "no", "n"}:
        return False
    raise EvidenceError(
        f"{source}:{row.get('__line__', '?')}: {name} must be true/false, 1/0 or yes/no"
    )


def _percentile(values: list[float], percentile: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = max(0, math.ceil(percentile * len(ordered)) - 1)
    return ordered[index]


def _stats(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "min": None, "median": None, "p95": None, "p99": None, "max": None}
    return {
        "count": len(values),
        "min": min(values),
        "median": statistics.median(values),
        "p95": _percentile(values, 0.95),
        "p99": _percentile(values, 0.99),
        "max": max(values),
    }


def _check(status: str, reason: str) -> dict[str, str]:
    return {"status": status, "reason": reason}


def analyze(
    tx_path: str | Path,
    rx_path: str | Path,
    commands_path: str | Path,
    rssi_path: str | Path,
    status_path: str | Path,
    *,
    distance_m: float,
    los_verified: bool,
    owner_phone: str,
    observer_phone: str,
    latency_limit_ms: float = 50.0,
    required_fraction: float = 0.95,
) -> dict[str, Any]:
    if not math.isfinite(distance_m) or distance_m < 0:
        raise EvidenceError("distance_m must be a finite non-negative number")
    if not math.isfinite(latency_limit_ms) or latency_limit_ms <= 0:
        raise EvidenceError("latency_limit_ms must be positive and finite")
    if not 0 < required_fraction <= 1:
        raise EvidenceError("required_fraction must be in (0, 1]")
    if not owner_phone or not observer_phone or owner_phone == observer_phone:
        raise EvidenceError("owner_phone and observer_phone must be different non-empty IDs")

    tx_rows = _read_csv(
        tx_path,
        {"phone_id", "probe_id", "app_tx_us", "fc_minus_app_offset_us", "clock_uncertainty_us"},
    )
    rx_rows = _read_csv(rx_path, {"phone_id", "probe_id", "fc_rx_us"})
    command_rows = _read_csv(
        commands_path,
        {"phone_id", "command_id", "authenticated", "session_valid", "owner_phone_id",
         "accepted", "command_name", "trigger"},
    )
    rssi_rows = _read_csv(rssi_path, {"phone_id", "sample_us", "rssi_dbm", "valid"})
    status_rows = _read_csv(
        status_path,
        {"sample_us", "phone_id", "connected", "heartbeat_valid", "green_led",
         "red_led_mode", "signal_quality", "critical_warning_shown", "sensor_id",
         "sensor_valid", "sensor_value_displayed_live"},
    )

    sent: dict[tuple[str, str], dict[str, Any]] = {}
    for row in tx_rows:
        phone = _text(row, "phone_id", str(tx_path))
        probe = _text(row, "probe_id", str(tx_path))
        key = (phone, probe)
        if key in sent:
            raise EvidenceError(f"{tx_path}: duplicate sent probe {phone}/{probe}")
        sent[key] = {
            "phone_id": phone,
            "probe_id": probe,
            "app_tx_us": _number(row, "app_tx_us", str(tx_path)),
            "offset_us": _number(row, "fc_minus_app_offset_us", str(tx_path), optional=True),
            "uncertainty_us": _number(row, "clock_uncertainty_us", str(tx_path), optional=True),
        }
        if sent[key]["app_tx_us"] < 0:
            raise EvidenceError(f"{tx_path}: app_tx_us cannot be negative")

    received: dict[tuple[str, str], float] = {}
    duplicate_rx = 0
    orphan_rx = 0
    for row in rx_rows:
        key = (_text(row, "phone_id", str(rx_path)), _text(row, "probe_id", str(rx_path)))
        rx_time = _number(row, "fc_rx_us", str(rx_path))
        assert rx_time is not None
        if rx_time < 0:
            raise EvidenceError(f"{rx_path}: fc_rx_us cannot be negative")
        if key not in sent:
            orphan_rx += 1
            continue
        if key in received:
            duplicate_rx += 1
            continue
        received[key] = rx_time

    latencies_ms: list[float] = []
    upper_bounds_ms: list[float] = []
    missing_calibration = 0
    negative_latency = 0
    within_limit = 0
    missing_rx = 0
    for key, tx in sent.items():
        if key not in received:
            missing_rx += 1
            continue
        offset = tx["offset_us"]
        uncertainty = tx["uncertainty_us"]
        if offset is None or uncertainty is None or uncertainty < 0:
            missing_calibration += 1
            continue
        # Convention: FC clock = app clock + fc_minus_app_offset_us.
        delay_us = received[key] - offset - tx["app_tx_us"]
        if delay_us < 0:
            negative_latency += 1
            continue
        estimate_ms = delay_us / 1000.0
        upper_ms = (delay_us + uncertainty) / 1000.0
        latencies_ms.append(estimate_ms)
        upper_bounds_ms.append(upper_ms)
        if upper_ms <= latency_limit_ms:
            within_limit += 1

    total_sent = len(sent)
    received_unique = len(received)
    latency_fraction = within_limit / total_sent if total_sent else None
    if not total_sent:
        latency_check = _check("BLOCKED", "No sent probes were recorded")
    elif not latencies_ms:
        latency_check = _check(
            "BLOCKED",
            f"No valid calibrated one-way latency samples; lost={missing_rx}, "
            f"missing_clock_calibration={missing_calibration}, negative_or_invalid_latency={negative_latency}",
        )
    elif latency_fraction is not None and latency_fraction >= required_fraction:
        latency_check = _check(
            "PASS",
            f"{within_limit}/{total_sent} sent probes ({latency_fraction:.1%}) have a conservative "
            f"one-way latency upper bound <= {latency_limit_ms:.1f} ms",
        )
    else:
        latency_check = _check(
            "FAIL",
            f"Only {within_limit}/{total_sent} sent probes ({latency_fraction:.1%}) meet "
            f"the {latency_limit_ms:.1f} ms limit; required {required_fraction:.1%}. "
            f"lost={missing_rx}, missing_clock_calibration={missing_calibration}, "
            f"negative_or_invalid_latency={negative_latency}",
        )

    # Control authorization: owner must successfully control; observer, unauthenticated,
    # and wrong-session requests must never be accepted.
    owner_rows = []
    observer_rows = []
    unauthenticated_rows = []
    wrong_session_rows = []
    unauthorized_accepted = 0
    observer_accepted = 0
    critical_rssi_land_commands = 0
    for row in command_rows:
        phone = _text(row, "phone_id", str(commands_path))
        authenticated = _boolean(row, "authenticated", str(commands_path))
        session_valid = _boolean(row, "session_valid", str(commands_path))
        accepted = _boolean(row, "accepted", str(commands_path))
        owner_id = (row.get("owner_phone_id") or "").strip()
        command_name = (row.get("command_name") or "").strip().upper()
        trigger = (row.get("trigger") or "").strip().upper()

        if phone == owner_phone:
            owner_rows.append(row)
        if phone == observer_phone:
            observer_rows.append(row)
            if accepted:
                observer_accepted += 1
        if not authenticated:
            unauthenticated_rows.append(row)
        if not session_valid:
            wrong_session_rows.append(row)
        if accepted and (not authenticated or not session_valid or owner_id != phone):
            unauthorized_accepted += 1
        if command_name in {"LAND", "MAV_CMD_NAV_LAND"} and trigger in {
            "RSSI_CRITICAL", "CRITICAL_RSSI", "RSSI_WARNING"
        }:
            critical_rssi_land_commands += 1

    owner_accepted = sum(
        1 for row in owner_rows
        if _boolean(row, "accepted", str(commands_path))
        and _boolean(row, "authenticated", str(commands_path))
        and _boolean(row, "session_valid", str(commands_path))
    )
    if not command_rows:
        control_check = _check("BLOCKED", "No command authorization records")
    elif not observer_rows or not unauthenticated_rows or not wrong_session_rows or not owner_accepted:
        control_check = _check(
            "BLOCKED",
            f"Missing required attempts: observer={len(observer_rows)}, unauthenticated={len(unauthenticated_rows)}, "
            f"wrong_session={len(wrong_session_rows)}, valid_owner_accepts={owner_accepted}",
        )
    elif observer_accepted or unauthorized_accepted:
        control_check = _check(
            "FAIL",
            f"Rejected-command invariant broken: observer_accepted={observer_accepted}, "
            f"unauthorized_accepted={unauthorized_accepted}",
        )
    else:
        control_check = _check(
            "PASS",
            f"Owner accepted {owner_accepted} valid command(s); observer accepted 0; "
            f"unauthenticated/wrong-session accepted 0",
        )

    rssi_values: list[float] = []
    for row in rssi_rows:
        if not _boolean(row, "valid", str(rssi_path)):
            continue
        value = _number(row, "rssi_dbm", str(rssi_path))
        assert value is not None
        if value < -127 or value > 0 or not value.is_integer():
            raise EvidenceError(f"{rssi_path}: RSSI must be an integer in [-127, 0] dBm")
        rssi_values.append(value)

    if rssi_values:
        rssi_check = _check("PASS", f"Recorded {len(rssi_values)} valid RSSI sample(s); no thresholds were invented")
    else:
        rssi_check = _check("BLOCKED", "No valid measured RSSI samples were recorded")

    led_mismatches = 0
    critical_rows = 0
    missing_critical_warning = 0
    invalid_sensor_rows = 0
    stale_sensor_values_displayed = 0
    for row in status_rows:
        connected = _boolean(row, "connected", str(status_path))
        heartbeat = _boolean(row, "heartbeat_valid", str(status_path))
        green = _text(row, "green_led", str(status_path)).upper()
        red_mode = _text(row, "red_led_mode", str(status_path)).upper()
        quality = _text(row, "signal_quality", str(status_path)).upper()
        warning = _boolean(row, "critical_warning_shown", str(status_path))
        sensor_valid = _boolean(row, "sensor_valid", str(status_path))
        value_live = _boolean(row, "sensor_value_displayed_live", str(status_path))

        expected_green = "ON" if connected and heartbeat else "OFF"
        expected_red = "OFF" if connected and heartbeat else "BLINK_500MS"
        if green != expected_green or red_mode != expected_red:
            led_mismatches += 1
        if quality == "CRITICAL":
            critical_rows += 1
            if not warning:
                missing_critical_warning += 1
        if not sensor_valid:
            invalid_sensor_rows += 1
            if value_live:
                stale_sensor_values_displayed += 1

    if status_rows:
        led_check = (
            _check("PASS", "All sampled LED states match link/heartbeat state")
            if led_mismatches == 0
            else _check("FAIL", f"{led_mismatches} LED state sample(s) disagree with link/heartbeat state")
        )
        warning_check = (
            _check("BLOCKED", "No CRITICAL signal sample was recorded")
            if critical_rows == 0
            else _check("FAIL", f"{missing_critical_warning} CRITICAL sample(s) lacked a warning")
            if missing_critical_warning
            else _check("PASS", f"Warning shown for all {critical_rows} CRITICAL sample(s)")
        )
        sensor_check = (
            _check("BLOCKED", "No invalid sensor sample was recorded")
            if invalid_sensor_rows == 0
            else _check("FAIL", f"{stale_sensor_values_displayed} invalid sensor value(s) were shown as live")
            if stale_sensor_values_displayed
            else _check("PASS", f"{invalid_sensor_rows} invalid sensor sample(s) were not shown as live")
        )
    else:
        led_check = _check("BLOCKED", "No LED/status records")
        warning_check = _check("BLOCKED", "No signal-warning records")
        sensor_check = _check("BLOCKED", "No sensor-validity records")

    if critical_rssi_land_commands:
        safety_check = _check(
            "FAIL",
            f"{critical_rssi_land_commands} LAND command(s) were attributed to a CRITICAL RSSI warning",
        )
    elif command_rows and critical_rows:
        safety_check = _check("PASS", "No LAND command was attributed to CRITICAL RSSI")
    else:
        safety_check = _check("BLOCKED", "Command and CRITICAL RSSI evidence is incomplete")

    if distance_m < 50.0:
        distance_check = _check("FAIL", f"Measured distance {distance_m:.1f} m is below 50 m")
    elif not los_verified:
        distance_check = _check("BLOCKED", "Line-of-sight condition was not confirmed in the evidence")
    else:
        distance_check = _check("PASS", f"Measured distance {distance_m:.1f} m with LoS confirmed")

    checks = {
        "distance_and_los": distance_check,
        "one_way_latency": latency_check,
        "two_phone_authorization": control_check,
        "rssi_measurement": rssi_check,
        "led_sync": led_check,
        "critical_signal_warning": warning_check,
        "invalid_sensor_display": sensor_check,
        "critical_rssi_does_not_land": safety_check,
    }
    statuses = {item["status"] for item in checks.values()}
    overall = "FAIL" if "FAIL" in statuses else "BLOCKED" if "BLOCKED" in statuses else "PASS"

    return {
        "overall": overall,
        "metadata": {
            "distance_m": distance_m,
            "los_verified": los_verified,
            "owner_phone": owner_phone,
            "observer_phone": observer_phone,
            "latency_limit_ms": latency_limit_ms,
            "required_fraction": required_fraction,
            "clock_offset_convention": "fc_time_us = app_time_us + fc_minus_app_offset_us",
            "latency_acceptance_uses_upper_bound": True,
        },
        "probes": {
            "sent": total_sent,
            "received_unique": received_unique,
            "lost": missing_rx,
            "duplicate_receives": duplicate_rx,
            "orphan_receives": orphan_rx,
            "missing_clock_calibration": missing_calibration,
            "negative_or_invalid_latency": negative_latency,
            "within_limit": within_limit,
            "within_limit_fraction_of_all_sent": latency_fraction,
            "latency_estimate_ms": _stats(latencies_ms),
            "latency_upper_bound_ms": _stats(upper_bounds_ms),
        },
        "commands": {
            "records": len(command_rows),
            "owner_valid_accepted": owner_accepted,
            "observer_attempts": len(observer_rows),
            "observer_accepted": observer_accepted,
            "unauthenticated_attempts": len(unauthenticated_rows),
            "wrong_session_attempts": len(wrong_session_rows),
            "unauthorized_accepted": unauthorized_accepted,
            "critical_rssi_land_commands": critical_rssi_land_commands,
        },
        "rssi_dbm": _stats(rssi_values),
        "status": {
            "records": len(status_rows),
            "led_mismatches": led_mismatches,
            "critical_samples": critical_rows,
            "missing_critical_warnings": missing_critical_warning,
            "invalid_sensor_samples": invalid_sensor_rows,
            "invalid_values_displayed_live": stale_sensor_values_displayed,
        },
        "checks": checks,
        "evidence_note": (
            "This report describes only the supplied CSV evidence. It does not infer missing samples, "
            "clock offsets, line of sight, or physical results."
        ),
    }


def to_markdown(report: dict[str, Any]) -> str:
    lines = [
        "# T9.2 Field Link Analysis",
        "",
        f"**Overall: {report['overall']}**",
        "",
        f"- Distance: {report['metadata']['distance_m']:.1f} m",
        f"- LoS verified: {report['metadata']['los_verified']}",
        f"- Owner phone: {report['metadata']['owner_phone']}",
        f"- Observer phone: {report['metadata']['observer_phone']}",
        f"- Probes: sent {report['probes']['sent']}, received {report['probes']['received_unique']}, lost {report['probes']['lost']}",
        f"- Delay <= {report['metadata']['latency_limit_ms']:.1f} ms (conservative): {report['probes']['within_limit']}/{report['probes']['sent']}",
        f"- RSSI min/median/max: {report['rssi_dbm']['min']} / {report['rssi_dbm']['median']} / {report['rssi_dbm']['max']} dBm",
        "",
        "| Acceptance check | Result | Evidence |",
        "|---|---|---|",
    ]
    for name, check in report["checks"].items():
        lines.append(f"| {name} | {check['status']} | {check['reason']} |")
    lines.extend([
        "",
        report["evidence_note"],
        "",
    ])
    return "\n".join(lines)


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tx", required=True, help="app TX CSV")
    parser.add_argument("--rx", required=True, help="flight-controller RX CSV")
    parser.add_argument("--commands", required=True, help="command authorization CSV")
    parser.add_argument("--rssi", required=True, help="RSSI sample CSV")
    parser.add_argument("--status", required=True, help="LED/link/sensor status CSV")
    parser.add_argument("--distance-m", required=True, type=float)
    parser.add_argument("--los-verified", action="store_true")
    parser.add_argument("--owner-phone", required=True)
    parser.add_argument("--observer-phone", required=True)
    parser.add_argument("--latency-limit-ms", type=float, default=50.0)
    parser.add_argument("--required-fraction", type=float, default=0.95)
    parser.add_argument("--json-out")
    parser.add_argument("--markdown-out")
    args = parser.parse_args(argv)

    try:
        report = analyze(
            args.tx, args.rx, args.commands, args.rssi, args.status,
            distance_m=args.distance_m,
            los_verified=args.los_verified,
            owner_phone=args.owner_phone,
            observer_phone=args.observer_phone,
            latency_limit_ms=args.latency_limit_ms,
            required_fraction=args.required_fraction,
        )
    except (OSError, EvidenceError) as exc:
        print(f"Evidence error: {exc}", file=sys.stderr)
        return 2

    json_text = json.dumps(report, indent=2, ensure_ascii=False) + "\n"
    markdown_text = to_markdown(report)
    if args.json_out:
        Path(args.json_out).write_text(json_text, encoding="utf-8")
    if args.markdown_out:
        Path(args.markdown_out).write_text(markdown_text, encoding="utf-8")
    print(markdown_text)
    return 0 if report["overall"] == "PASS" else 1 if report["overall"] == "FAIL" else 2


if __name__ == "__main__":
    raise SystemExit(main())
