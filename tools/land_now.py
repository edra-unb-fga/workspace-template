#!/usr/bin/env python3
"""Ask the flight adapter to end the mission and land, and print its answer.

It talks to the adapter only, so it works when the mission program hangs. A pilot or PX4 in control stays in control:
the adapter refuses then.
"""

import argparse
import sys

import rclpy
from flight_interfaces.srv import LandNow

SERVICE = 'flight/land_now'
ANSWER_TIMEOUT_S = 5.0


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()  # nothing but --help. A typo must not land the drone
    rclpy.init()
    node = rclpy.create_node('land_now')
    try:
        client = node.create_client(LandNow, SERVICE)
        if not client.wait_for_service(timeout_sec=ANSWER_TIMEOUT_S):
            print(f'No answer: {SERVICE} does not exist, so the flight adapter is not running.', file=sys.stderr)
            return 1
        pending = client.call_async(LandNow.Request(reason='tools/demo land'))
        rclpy.spin_until_future_complete(node, pending, timeout_sec=ANSWER_TIMEOUT_S)
        if not pending.done():
            print(f'No answer from the flight adapter within {ANSWER_TIMEOUT_S:g} s.', file=sys.stderr)
            return 1
        answer = pending.result()
        print(f'land now {"accepted" if answer.accepted else "refused"} (code {answer.code}): {answer.message}')
        return 0 if answer.accepted else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
