"""Explicitly enable or disable VR control and related-pose publication.

Enabling establishes the driver's relative-pose reference at that time.
Do not automatically retry an enable after a timeout: the switch may have changed.
"""
import argparse
import math

import x2robot_sdk


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", help="MiniPC host:port, e.g. 192.168.1.10:55051")
    parser.add_argument("--enabled", choices=("true", "false"), required=True)
    parser.add_argument("--timeout", type=float, default=3, help="request deadline in seconds")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    connected = x2robot_sdk.connect(args.address)
    if not connected.is_success:
        raise RuntimeError(connected.error)
    with connected.data as robot:
        setter = getattr(getattr(robot, "vr", None), "set_control_enabled", None)
        if not callable(setter):
            raise RuntimeError("Connected device does not support VR control switching")
        enabled = args.enabled == "true"
        result = setter(enabled, timeout=args.timeout)
        if not result.is_success:
            raise RuntimeError(f"{result.error}; request_id={result.request_id}")
        print(f"VR control enabled={enabled}: accepted")


if __name__ == "__main__":
    main()
