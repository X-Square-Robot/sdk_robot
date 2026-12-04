"""Create a device-specific replay command profile using the server's head.yml."""

import argparse
import configparser
import math
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, help="public SDK model, e.g. quanta_x1")
    parser.add_argument("--head-config", required=True, type=Path, help="head.yml used by this device's SDK server")
    parser.add_argument("--output", required=True, type=Path, help="new .conf file to use with --command-limits")
    args = parser.parse_args()
    cfg = configparser.ConfigParser(interpolation=None)
    with (Path(__file__).resolve().parents[3] / "config/replay_joint_limits.conf").open() as src:
        cfg.read_file(src)
    section = args.model + ".head_joint_states"
    if section not in cfg:
        parser.error("no bundled head profile for " + args.model)
    with args.head_config.open() as src:
        head = yaml.safe_load(src)
    if not isinstance(head, dict) or head.get("module_name") != "head_controller" or not isinstance(head.get("state_limit"), dict):
        parser.error("expected head_controller state_limit in head.yml")
    angles = head["state_limit"]
    for axis in ("pitch", "yaw"):
        bounds = [angles.get(axis + "_" + side) for side in ("lower", "upper")]
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in bounds) or bounds[0] > bounds[1]:
            parser.error("invalid " + axis + " bounds")
    for side in ("lower", "upper"):
        cfg[section][side] = ", ".join(str(angles[axis + "_" + side]) for axis in ("pitch", "yaw"))
    with args.output.open("x", encoding="utf-8") as dst:
        cfg.write(dst)
    print(f"{args.output}: {section} lower={cfg[section]['lower']} upper={cfg[section]['upper']} (rad)")


if __name__ == "__main__":
    main()
