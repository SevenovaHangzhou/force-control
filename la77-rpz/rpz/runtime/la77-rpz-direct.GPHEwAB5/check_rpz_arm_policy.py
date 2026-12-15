"""Compare the decision and protection settings of a matching RPZ profile pair."""
import argparse
import sys
from pathlib import Path

import yaml


SECTIONS = ("tare", "policy", "forward", "valve")
TIMING = ("update_period_ms", "input_timeout_ms", "pose_sync_tolerance_ms", "command_ttl_ms")


def policy_values(path):
    params = yaml.safe_load(path.read_text(encoding="utf-8"))["/**"]["ros__parameters"]
    values = {name: params[name] for name in TIMING}
    for section in SECTIONS:
        values.update({f"{section}.{name}": value for name, value in params[section].items()})
    return values


def differences(left, right):
    left_values, right_values = policy_values(left), policy_values(right)
    return sorted(name for name in left_values.keys() | right_values.keys()
                  if left_values.get(name) != right_values.get(name))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("profile", nargs="?", help="Profile suffix, e.g. 20 or 30-tilt")
    args = parser.parse_args()
    left_profiles = {path.stem.removeprefix("left-r2-") for path in args.directory.glob("left-r2-*.yaml")}
    right_profiles = {path.stem.removeprefix("right-r2-") for path in args.directory.glob("right-r2-*.yaml")}
    profiles = {args.profile} if args.profile else left_profiles | right_profiles
    if not profiles:
        parser.error("no RPZ profile pairs found")
    failures = []
    for profile in sorted(profiles):
        if profile not in left_profiles or profile not in right_profiles:
            failures.append(f"{profile}: missing matching arm profile")
            continue
        try:
            fields = differences(args.directory / f"left-r2-{profile}.yaml",
                                 args.directory / f"right-r2-{profile}.yaml")
        except (KeyError, OSError, TypeError, AttributeError, yaml.YAMLError) as exc:
            failures.append(f"{profile}: invalid decision or protection configuration ({type(exc).__name__})")
            continue
        if fields:
            failures.append(f"{profile}: {', '.join(fields)}")
    if failures:
        print("RPZ_ARM_POLICY_MISMATCH: " + " | ".join(failures), file=sys.stderr)
        return 1
    print(f"RPZ arm policy matched for {len(profiles)} profile pair(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
