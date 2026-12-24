"""Run both finish controls. Only a witnessed counterexample can pass the negative arm."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def verify(report, kind, negative):
    """Check the observations independently of console text and shell exit status."""
    def count(key):
        value = report[key]
        require(type(value) is int and value >= 0, f"invalid count: {key}")
        return value

    def number(key):
        value = report[key]
        require(type(value) in (int, float) and math.isfinite(value), f"invalid measurement: {key}")
        return value

    require(isinstance(report, dict) and report.get("schema") == f"fsac.{kind}_finish_smoke/v1",
            "wrong or missing finish report")
    require(count("state_msgs") and count("raw_path_msgs") and count("cmd_msgs") > 20,
            "missing state, reference path or command stream")
    require(count("cmd_bad_frame") == count("cmd_bad_checksum") == 0, "invalid command stream")
    require(count("finish_event_count") == (0 if negative else 1), "unexpected finish count")
    event_enabled = not negative or kind == "skidpad"
    require(report["enable_finish_event"] is event_enabled, "wrong event source")
    # HuatSystemState: STOPKIND_NONE=0, STOPKIND_REQUEST=2. A watchdog stop proves neither case.
    require(count("stop_kind") == (0 if negative else 2)
            and report["stop_active"] is (not negative) and report["can_drive"] is negative,
            "missing or contradictory arbiter state")
    speed = abs(number("v_final"))

    if kind == "skidpad":
        laps = count("track_laps")
        require(0 < laps < 3 and count("required_laps") == (3 if negative else laps), "wrong lap requirement")
        require(report["profiler_confirmed"] is True, "reference path was not forwarded")
        require(0 <= number("max_lateral_dev") <= number("lateral_max_allowed") <= 1.0,
                "outside skidpad corridor")
        require(report["stopped"] is True and speed <= 0.1, "vehicle did not stop")
        if negative:
            require(count("matched_reference_points") == count("reference_points") >= 100,
                    "incomplete reference traversal")
    else:
        require(report["crossed"] is True and 0 < number("finish_x") < number("runout_end_m"),
                "missing finish crossing or invalid track metadata")
        exceeded = number("x_max") > report["runout_end_m"]
        require(report["runout_exceeded"] is negative and exceeded == negative
                and report["stopped"] is (not negative) and report["x_max"] >= report["finish_x"],
                "wrong acceleration runout outcome")


def run(kind, output):
    name = "acceleration" if kind == "accel" else "skidpad"
    script = Path(__file__).with_name(f"{name}_finish_smoke.sh")
    # Keep the caller's wall budget (slow WSL), but isolate both controls from manual experiments.
    env = os.environ.copy()
    for key in ("REQUIRED_LAPS", "TRACK_ID", "TRACKS_DIR", "STOP_EPS", "MAX_V",
                "LATERAL_MAX", "BRAKE_DECEL", "SAFETY"):
        env.pop(key, None)
    report_name = f"{kind}_finish_report.json"
    for arm in ("positive", "negative"):
        directory = output / arm
        directory.mkdir(parents=True, exist_ok=True)
        for filename in (report_name, "exit-code.txt"):
            (directory / filename).unlink(missing_ok=True)

    for arm in ("positive", "negative"):
        negative = arm == "negative"
        directory = output / arm
        env["ENABLE_FINISH_EVENT"] = "0" if negative and kind == "accel" else "1"
        if negative and kind == "skidpad":
            env["REQUIRED_LAPS"] = "3"
        print(f"=== {kind} finish: {arm} ===", flush=True)
        rc = subprocess.run(["bash", str(script), str(directory)], env=env).returncode
        (directory / "exit-code.txt").write_text(f"{rc}\n")
        require(rc == int(negative), f"{arm}: expected rc={int(negative)}, got {rc}")
        verify(json.loads((directory / report_name).read_text()), kind, negative)
    print(f"PASS {kind}: positive finish and intended negative control verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("skidpad", "accel"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        run(args.kind, args.output)
    except (OSError, ValueError, KeyError, OverflowError) as exc:
        sys.exit(f"FAIL {args.kind} finish: {exc}")
