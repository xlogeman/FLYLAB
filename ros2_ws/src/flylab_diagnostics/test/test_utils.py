"""Shared single-node DDS polling for the recorder fixtures."""
import time
import rclpy


def waiter(node, status, timeout=10, interval=.05):
    def wait(check):
        deadline = time.monotonic() + timeout
        while not check():
            if time.monotonic() >= deadline:
                raise AssertionError(f'No expected update in {timeout}s. Last status: {status}')
            rclpy.spin_once(node, timeout_sec=interval)
    return wait
