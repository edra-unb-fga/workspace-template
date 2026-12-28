"""Bounded retries for idempotent ROS requests, including launch timers that cannot spin."""

import time

import rclpy


class RepeatableRequest:
    """One pending call. The caller may also require confirmation on a topic before it stops asking."""

    def __init__(self, node, client, request):
        self.node, self.client, self.request = node, client, request
        self.pending = None
        self.sent = False

    def forget(self):
        if self.pending is not None and not self.pending.done():
            self.client.remove_pending_request(self.pending)
        self.pending = None

    def ask(self, wait_s=0.0):
        self.forget()
        if self.client.wait_for_service(timeout_sec=wait_s):
            if self.sent:
                self.node.get_logger().warning(f'Repeating request to {self.client.srv_name}')
            self.sent = True
            self.pending = self.client.call_async(self.request)
        return self.pending

    def call(self, timeout_s, discovery_s):
        deadline = time.monotonic() + timeout_s
        try:
            for _ in range(3):
                pending = self.ask(min(discovery_s, max(0.0, deadline - time.monotonic())))
                if pending is None or (left := deadline - time.monotonic()) <= 0:
                    break
                rclpy.spin_until_future_complete(self.node, pending, timeout_sec=min(left, timeout_s / 3))
                if pending.done():
                    return pending.result()
        finally:
            self.forget()
        return None
