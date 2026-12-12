"""Run an rclpy node and shut it down quietly on Ctrl+C.

Ctrl+C in a `ros2 launch` terminal delivers SIGINT twice: once from the
terminal to the whole process group and once forwarded by launch. The second
signal used to interrupt destroy_node() and print a KeyboardInterrupt
traceback. Ignoring SIGINT once shutdown has started avoids that.
"""

import signal

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException


def run(node_factory, executor_factory=None):
    rclpy.init()
    node = None
    try:
        node = node_factory()
        rclpy.spin(node, executor=executor_factory() if executor_factory else None)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        try:
            rclpy.try_shutdown()
        except RCLError:
            pass  # rclpy's own SIGINT handler shut the context down first (seen under Zenoh).


SIMULATOR_NODE = 'raphael_scan_demo'


def count_demo_simulators(node):
    """Number of Raphael demo simulators visible on this node's ROS domain."""
    return sum(1 for name, _ in node.get_node_names_and_namespaces() if name == SIMULATOR_NODE)
