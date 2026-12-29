# SPDX-License-Identifier: Apache-2.0
"""Helpers for launch tests: a node that collects messages and waits for conditions."""
import collections
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile


class Probe:
    def __init__(self, name='probe'):
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node(name, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.messages = collections.defaultdict(list)
        self.arrival = collections.defaultdict(list)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:    # the context is gone at the end of the test
            pass

    def listen(self, kind, topic, qos=None):
        def keep(m):
            self.messages[topic].append(m)
            self.arrival[topic].append(time.time())
        self.node.create_subscription(kind, topic, keep, qos or QoSProfile(depth=100))

    def last(self, topic):
        m = self.messages[topic]
        return m[-1] if m else None

    def wait(self, condition, limit=10.0):
        end = time.monotonic() + limit
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(0.01)
        return bool(condition())

    def wait_for(self, topic, condition=lambda m: True, limit=10.0):
        """The first message after this call that fulfils the condition, else None."""
        n = len(self.messages[topic])
        found = []

        def check():
            for m in self.messages[topic][n:]:
                if condition(m):
                    found.append(m)
                    return True
            return False
        self.wait(check, limit)
        return found[0] if found else None

    def rate(self, topic, seconds=2.0):
        """Messages per second, measured now."""
        n, t = len(self.arrival[topic]), time.monotonic()
        time.sleep(seconds)
        return (len(self.arrival[topic]) - n) / (time.monotonic() - t)

    def call(self, kind, name, limit=5.0, **fields):
        client = self.node.create_client(kind, name)
        if not client.wait_for_service(limit):
            raise RuntimeError(f'no service {name}')
        future = client.call_async(kind.Request(**fields))
        if not self.wait(future.done, limit):
            raise RuntimeError(f'no answer from {name}')
        self.node.destroy_client(client)
        return future.result()

    def close(self):
        self.executor.shutdown()
        rclpy.try_shutdown(context=self.context)


def stamp_ns(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
