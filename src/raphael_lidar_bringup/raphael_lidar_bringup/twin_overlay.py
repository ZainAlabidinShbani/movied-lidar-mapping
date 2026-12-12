"""Text overlay for the live twin: battery, measured speed and commanded speed.

Display-only: subscribes to the robot's battery, odometry and the safeguard's
output command, and publishes one TEXT_VIEW_FACING marker above the base.

Staleness never uses the laptop's wall clock, because the laptop and robot
clocks may disagree. Odometry counts as stale when its stamp is more than
stale_after_s behind the newest robot stamp seen on any subscribed topic, or
when no odometry has arrived for stale_after_s of laptop monotonic time.
"""

import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from .node_runner import run
from .safety import DisplayOnlyNode


OVERLAY_TOPIC = '/raphael/twin/overlay'
GREEN = (0.20, 0.85, 0.30)
ORANGE = (1.00, 0.60, 0.10)
RED = (0.95, 0.20, 0.15)
GREY = (0.55, 0.55, 0.55)


def _number(value, digits=2):
    if value is None or not math.isfinite(value):
        return '--'
    text = f'{value:.{digits}f}'
    return '0.00' if text == '-0.00' else text


def battery_percent(fraction):
    """BatteryState.percentage is 0-1 on Raphael; tolerate a 0-100 publisher too."""
    if fraction is None or not math.isfinite(fraction) or fraction < 0:
        return None
    return fraction * 100.0 if fraction <= 1.0 else min(fraction, 100.0)


def format_overlay(battery, v, w, cmd_v, cmd_w, stale=False):
    percent = battery_percent(battery)
    battery_text = '--' if percent is None else f'{percent:.0f}'
    text = (f'Battery {battery_text} % | v {_number(v)} m/s ω {_number(w)} rad/s | '
            f'cmd v {_number(cmd_v)} ω {_number(cmd_w)}')
    return text + ' | odom stale' if stale else text


def battery_colour(battery, warn=0.5, low=0.2):
    percent = battery_percent(battery)
    if percent is None:
        return GREY
    if percent >= warn * 100:
        return GREEN
    if percent >= low * 100:
        return ORANGE
    return RED


def odom_is_stale(odom_stamp_ns, newest_robot_stamp_ns, odom_receive_age_s, stale_after_s=1.0):
    """Stale by robot stamps (no laptop clock) or by receive age (laptop monotonic)."""
    if odom_stamp_ns is None:
        return True
    if (newest_robot_stamp_ns - odom_stamp_ns) / 1e9 > stale_after_s:
        return True
    return odom_receive_age_s > stale_after_s


class TwinOverlay(DisplayOnlyNode):
    def __init__(self, node_name='raphael_twin_overlay', **kwargs):
        super().__init__(node_name, **kwargs)
        self.frame = self.declare_parameter('base_frame', 'raphael_base_link').value
        self.height = float(self.declare_parameter('text_height_m', 1.2).value)
        self.size = float(self.declare_parameter('text_size_m', 0.12).value)
        self.stale_after = float(self.declare_parameter('stale_after_s', 1.0).value)
        battery_topic = self.declare_parameter('battery_topic', '/raphael/battery_state').value
        odom_topic = self.declare_parameter('odom_topic', '/raphael/odom').value
        cmd_topic = self.declare_parameter('cmd_topic', '/raphael/drive_train/cmd_vel').value
        out_topic = self.declare_parameter('overlay_topic', OVERLAY_TOPIC).value

        self.battery = None
        self.v = self.w = self.cmd_v = self.cmd_w = None
        self.odom_stamp_ns = None
        self.odom_received = None
        self.newest_stamp_ns = 0

        self.pub = self.create_publisher(Marker, out_topic, 10)
        self.create_subscription(BatteryState, battery_topic, self.on_battery, 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.create_subscription(Twist, cmd_topic, self.on_cmd, 10)
        # Keeps the overlay updating (and greying out) when odometry stops.
        self.create_timer(0.5, self.on_timer, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def note_stamp(self, stamp):
        self.newest_stamp_ns = max(self.newest_stamp_ns, Time.from_msg(stamp).nanoseconds)

    def on_battery(self, msg):
        self.battery = msg.percentage
        self.note_stamp(msg.header.stamp)

    def on_cmd(self, msg):
        self.cmd_v, self.cmd_w = msg.linear.x, msg.angular.z

    def on_odom(self, msg):
        self.v, self.w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self.odom_stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        self.odom_received = time.monotonic()
        self.note_stamp(msg.header.stamp)
        self.publish()

    def on_timer(self):
        if self.odom_received is None or time.monotonic() - self.odom_received > 0.5:
            self.publish()

    def publish(self):
        age = math.inf if self.odom_received is None else time.monotonic() - self.odom_received
        stale = odom_is_stale(self.odom_stamp_ns, self.newest_stamp_ns, age, self.stale_after)
        marker = Marker()
        # Zero stamp: RViz draws it at the latest base pose, whatever the clock offset.
        marker.header.frame_id = self.frame
        marker.ns = 'raphael_twin'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.z = self.height
        marker.pose.orientation.w = 1.0
        marker.scale.z = self.size
        r, g, b = GREY if stale else battery_colour(self.battery)
        marker.color = ColorRGBA(r=r, g=g, b=b, a=1.0)
        marker.text = format_overlay(self.battery, self.v, self.w, self.cmd_v, self.cmd_w, stale)
        self.pub.publish(marker)


def main():
    run(TwinOverlay)
