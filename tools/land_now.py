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
        request = LandNow.Request(reason='tools/demo land')
        # LandNow means land whoever is flying our mission now. It cannot restart a landing or take over from a pilot.
        try:
            from node_tools.service import RepeatableRequest

            answer = RepeatableRequest(node, client, request).call(ANSWER_TIMEOUT_S, 0.0)
        except Exception as exc:  # Whatever is wrong with our Python files, the request to land must go out.
            print(f'Asking once, because asking again does not work: {exc!r}', file=sys.stderr)
            pending = client.call_async(request)
            rclpy.spin_until_future_complete(node, pending, timeout_sec=ANSWER_TIMEOUT_S)
            answer = pending.result() if pending.done() else None
        if answer is None:
            print(f'No answer from the flight adapter within {ANSWER_TIMEOUT_S:g} s.', file=sys.stderr)
            return 1
        print(f'land now {"accepted" if answer.accepted else "refused"} (code {answer.code}): {answer.message}')
        return 0 if answer.accepted else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
