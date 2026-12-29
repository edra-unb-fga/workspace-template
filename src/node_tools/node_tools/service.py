"""Bounded retries for idempotent ROS requests, including launch timers that cannot spin."""

import time

import rclpy
from rclpy.task import Future


class RepeatableRequest:
    """Asks again while no answer comes. A slow answer to an earlier request counts as well.

    The caller may also require confirmation on a topic before it stops asking.
    """

    def __init__(self, node, client, request):
        self.node, self.client, self.request = node, client, request
        self.pending = []
        self.answer = Future()

    def forget(self):
        for pending in self.pending:
            if not pending.done():
                self.client.remove_pending_request(pending)
        self.pending = []
        self.answer = Future()

    def _hear(self, pending):
        if self.answer.done() or pending not in self.pending:
            return
        if error := pending.exception():
            self.answer.set_exception(error)
        else:
            self.answer.set_result(pending.result())

    def ask(self, wait_s=0.0):
        """Send the request and return the future of the first answer to any request, or None without a server."""
        if self.client.wait_for_service(timeout_sec=wait_s):
            if self.pending:
                self.node.get_logger().warning(f'Repeating request to {self.client.srv_name}')
            pending = self.client.call_async(self.request)
            self.pending.append(pending)
            pending.add_done_callback(self._hear)
        return self.answer if self.pending else None

    def call(self, timeout_s, discovery_s):
        """The answer, or None after timeout_s. Asks at most three times."""
        deadline = time.monotonic() + timeout_s
        try:
            for tries_left in (2, 1, 0):
                answer = self.ask(min(discovery_s, max(0.0, deadline - time.monotonic())))
                left = max(0.0, deadline - time.monotonic())
                if answer is None:
                    break
                rclpy.spin_until_future_complete(self.node, answer, timeout_sec=left / (tries_left + 1))
                if answer.done():
                    return answer.result()
        finally:
            self.forget()
        return None
