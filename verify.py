#!/usr/bin/env python3
"""Verify and compare two generic numeric CSV recordings, using the standard library.

Usage: python3 verify.py RECORDING_A RECORDING_B [--json]
Each argument is a recording directory or its recording.json. Both recordings are
validated against their own manifests and per-tick hashes before comparison.
Exit codes: 0 equal; 1 different; 2 incomplete, malformed, or inconsistent input.
Only saved numeric input/state values are covered; this does not validate a model.
"""
import argparse
import csv
from decimal import Decimal, InvalidOperation
import hashlib
import json
from pathlib import Path
import re
import sys


FILES = ("inputs.csv", "state.csv", "tick_hashes.csv")


def payload(inputs, state):
    return (json.dumps({"inputs": inputs, "state": state}, sort_keys=True,
                       separators=(",", ":"), ensure_ascii=True) + "\n").encode("ascii")


def number(value):
    if value == "":
        return None
    try:
        result = Decimal(value)
    except InvalidOperation as exc:
        raise ValueError("Non-numeric CSV value") from exc
    if not result.is_finite():
        raise ValueError("Non-finite CSV value")
    return result


def load(path):
    path = Path(path).expanduser().resolve()
    manifest_path = path / "recording.json" if path.is_dir() else path
    with manifest_path.open(encoding="utf-8") as handle:
        manifest = json.load(handle)
    if not isinstance(manifest, dict) or manifest.get("format") != "generic-csv-v1":
        raise ValueError("Unsupported recording format")
    ticks = manifest.get("ticks")
    if type(ticks) is not int or ticks < 0:
        raise ValueError("Invalid tick count")
    first = manifest.get("first_tick")
    last = manifest.get("last_tick")
    if ticks:
        if type(first) is not int or first < 0 or type(last) is not int or last != first + ticks - 1:
            raise ValueError("Invalid tick interval")
    elif first is not None or last is not None:
        raise ValueError("Empty recording must have no tick interval")
    tables, raw = {}, {}
    for filename in FILES:
        data = (manifest_path.parent / filename).read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        if digest != manifest.get("files", {}).get(filename):
            raise ValueError(f"{filename}: file hash mismatch")
        rows = list(csv.reader(data.decode("utf-8").splitlines()))
        if not rows:
            raise ValueError(f"{filename}: missing CSV header")
        expected = (["tick", "sha256"] if filename == FILES[2] else
                    ["tick", "time_s"] + manifest.get(
                        "input_fields" if filename == FILES[0] else "state_fields", []))
        if rows[0] != expected or len(set(expected)) != len(expected):
            raise ValueError(f"{filename}: invalid field schema")
        if len(rows) != ticks + 1:
            raise ValueError(f"{filename}: row count does not match manifest")
        records = []
        last_time = None
        for tick, row in enumerate(rows[1:], first if ticks else 0):
            if len(row) != len(expected) or row[0] != str(tick):
                raise ValueError(f"{filename}: malformed row at tick {tick}")
            record = dict(zip(expected, row))
            if filename != FILES[2]:
                values = {name: number(value) for name, value in record.items()}
                time_s = values["time_s"]
                if time_s is None or time_s < 0 or (last_time is not None and time_s <= last_time):
                    raise ValueError(f"{filename}: invalid time at tick {tick}")
                last_time = time_s
            elif not re.fullmatch("[0-9a-f]{64}", record["sha256"]):
                raise ValueError(f"{filename}: invalid tick hash")
            records.append(record)
        tables[filename], raw[filename] = records, data
    stream = hashlib.sha256()
    for inputs, state, tick_hash in zip(*(tables[name] for name in FILES)):
        if inputs["time_s"] != state["time_s"]:
            raise ValueError(f"Time mismatch at tick {inputs['tick']}")
        data = payload(inputs, state)
        if hashlib.sha256(data).hexdigest() != tick_hash["sha256"]:
            raise ValueError(f"Recorded tick hash mismatch at tick {inputs['tick']}")
        stream.update(data)
    if stream.hexdigest() != manifest.get("stream_sha256"):
        raise ValueError("Recorded stream hash mismatch")
    return manifest, tables, raw


def compare(a, b):
    ma, ta, ra = load(a)
    mb, tb, rb = load(b)
    result = dict(passed=ma == mb and ra == rb,
                  schema_equal=all(ma[k] == mb[k] for k in ("input_fields", "state_fields")),
                  ticks_a=ma["ticks"], ticks_b=mb["ticks"],
                  first_tick_a=ma["first_tick"], first_tick_b=mb["first_tick"],
                  stream_hash_equal=ma["stream_sha256"] == mb["stream_sha256"],
                  first_different_tick=None, first_difference=None,
                  bytes_equal={name: ra[name] == rb[name] for name in FILES},
                  max_abs_deviation_by_field={})
    for i, (left, right) in enumerate(zip(ta[FILES[2]], tb[FILES[2]]), 1):
        if left["sha256"] != right["sha256"]:
            result["first_different_tick"] = dict(a=left["tick"], b=right["tick"])
            break
    if ma["ticks"] != mb["ticks"] and result["first_different_tick"] is None:
        result["first_different_tick"] = dict(sample=min(ma["ticks"], mb["ticks"]) + 1,
                                               reason="sample missing from one recording")
    for filename in FILES[:2]:
        maxima = {}
        for tick, (left, right) in enumerate(zip(ta[filename], tb[filename]), 1):
            for field in left:
                if field not in right:
                    continue
                if left[field] != right[field] and result["first_difference"] is None:
                    result["first_difference"] = dict(file=filename, sample=tick, tick_a=left["tick"],
                                                      tick_b=right["tick"], field=field,
                                                      a=left[field], b=right[field])
                va, vb = number(left[field]), number(right[field])
                if va is not None and vb is not None:
                    maxima[field] = max(maxima.get(field, Decimal(0)), abs(va - vb))
        result["max_abs_deviation_by_field"][filename] = {key: str(value) for key, value in maxima.items()}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording_a")
    parser.add_argument("recording_b")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    try:
        result = compare(args.recording_a, args.recording_b)
    except (OSError, ValueError, TypeError, KeyError, csv.Error, UnicodeError) as exc:
        result = dict(passed=False, error=str(exc))
        print(json.dumps(result, indent=2) if args.json else f"ERROR: {exc}")
        return 2
    if args.json:
        print(json.dumps(result, indent=2))
    else:
        print("PASS" if result["passed"] else "FAIL")
        print(f"Ticks: {result['ticks_a']}/{result['ticks_b']}; schema equal: {result['schema_equal']}")
        print(f"Stream hash equal: {result['stream_hash_equal']}; bytes equal: {result['bytes_equal']}")
        print(f"First different tick: {result['first_different_tick']}")
        if result["first_difference"]:
            print("First differing value:", json.dumps(result["first_difference"]))
        print("Maximum absolute deviation per field:", json.dumps(result["max_abs_deviation_by_field"]))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
