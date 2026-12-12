"""Monitor fresh sensor stamps and battery state without publishing commands."""

import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, PointCloud2
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .policy import BatteryDecision, BatteryPolicy


class FleetWatchdog(LifecycleNode):
    def __init__(self):
        super().__init__('fleet_watchdog')
        self.declare_parameter('start_active', False)
        self.declare_parameter('front_topic', '/raphael/livox/lidar_192_168_24_57')
        self.declare_parameter('rear_topic', '/raphael/livox/lidar_192_168_24_58')
        self.declare_parameter('battery_topic', '/raphael/battery_state')
        self.declare_parameter('dock_contact_topic', '/raphael/dock/contact')
        self.declare_parameter('cloud_timeout_s', 0.6)
        self.declare_parameter('power_timeout_s', 3.0)
        self.declare_parameter('low_soc', 0.20)
        self.declare_parameter('resume_soc', 0.90)
        self.declare_parameter('min_charge_amp', 0.1)
        self.declare_parameter('charge_dwell_s', 3.0)
        self.resources = []
        self.active = False

    def now(self):
        if self.sim_clock:
            return self.get_clock().now().nanoseconds / 1e9
        return time.monotonic()

    def on_configure(self, state):
        def param(name):
            return self.get_parameter(name).value

        self.sim_clock = param('use_sim_time')
        self.cloud_timeout = param('cloud_timeout_s')
        self.power_timeout = param('power_timeout_s')
        try:
            if not all(math.isfinite(value) and value > 0
                       for value in (self.cloud_timeout, self.power_timeout)):
                raise ValueError('timeouts must be positive and finite')
            self.policy = BatteryPolicy(param('low_soc'), param('resume_soc'),
                                        param('min_charge_amp'), param('charge_dwell_s'))
            topics = [param(name) for name in
                      ('front_topic', 'rear_topic', 'battery_topic', 'dock_contact_topic')]
            if len(set(self.resolve_topic_name(topic) for topic in topics)) != len(topics):
                raise ValueError('watchdog input topics must be distinct')
            self.diag = self.create_lifecycle_publisher(
                DiagnosticArray, '/raphael/fleet/diagnostics', 5)
            self.resources.append((self.destroy_lifecycle_publisher, self.diag))
            callbacks = (self.front, self.rear, self.battery, self.contact)
            types = (PointCloud2, PointCloud2, BatteryState, Bool)
            for msg_type, topic, callback in zip(types, topics, callbacks):
                sub = self.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)
                self.resources.append((self.destroy_subscription, sub))
            service = self.create_service(Trigger, '~/acknowledge_undock', self.acknowledge_undock)
            self.resources.append((self.destroy_service, service))
            clock = self.get_clock() if self.sim_clock else Clock(clock_type=ClockType.STEADY_TIME)
            self.timer = self.create_timer(0.1, self.tick, clock=clock)
            self.timer.cancel()
            self.resources.append((self.destroy_timer, self.timer))
        except (ValueError, rclpy.exceptions.ROSException) as exc:
            self.get_logger().error(str(exc))
            self.on_cleanup(state)
            return TransitionCallbackReturn.FAILURE
        return super().on_configure(state)

    def on_activate(self, state):
        result = super().on_activate(state)
        if result == TransitionCallbackReturn.SUCCESS:
            self.clouds = {}
            self.power = None
            self.dock = None
            self.decision = BatteryDecision.HOLD
            self.resume_pending = False
            self.active = True
            self.timer.reset()
        return result

    def on_deactivate(self, state):
        self.active = False
        self.timer.cancel()
        self.policy.observe(self.now(), float('nan'), float('nan'), None)
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self.active = False
        for destroy, resource in reversed(self.resources):
            destroy(resource)
        self.resources.clear()
        return super().on_cleanup(state)

    def front(self, msg):
        self.observe_cloud('front', msg)

    def rear(self, msg):
        self.observe_cloud('rear', msg)

    def observe_cloud(self, name, msg):
        if not self.active or not msg.header.frame_id or not msg.width or not msg.height or not msg.data:
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        previous = self.clouds.get(name)
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp > 0 and -0.05 <= age <= self.cloud_timeout and (previous is None or stamp > previous[0]):
            self.clouds[name] = (stamp, self.now())

    def battery(self, msg):
        if self.active:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp > 0 and -0.05 <= age <= self.power_timeout:
                self.power = (self.now(), msg.percentage, msg.current)

    def contact(self, msg):
        if self.active:
            self.dock = (self.now(), msg.data)

    def acknowledge_undock(self, _request, response):
        if (self.active and self.resume_pending and self.dock is not None
                and not self.dock[1] and self.now() - self.dock[0] <= self.power_timeout):
            self.policy.acknowledge_undock()
            self.resume_pending = False
            response.success = True
        else:
            response.message = 'Require a resume request and fresh clear dock contact'
        return response

    def tick(self):
        now = self.now()
        missing = [sensor for sensor in ('front', 'rear')
                   if sensor not in self.clouds or now - self.clouds[sensor][1] > self.cloud_timeout]
        battery_fresh = self.power is not None and now - self.power[0] <= self.power_timeout
        dock_fresh = self.dock is not None and now - self.dock[0] <= self.power_timeout
        soc, current = self.power[1:] if battery_fresh else (float('nan'), float('nan'))
        sample_time = self.power[0] if battery_fresh else now
        charge_decision = self.policy.observe(
            sample_time, soc, current, self.dock[1] if dock_fresh else None)
        self.decision = BatteryDecision.HOLD if missing else charge_decision
        if self.decision == BatteryDecision.RESUME:
            self.resume_pending = True
        if not dock_fresh or not math.isfinite(soc) or not self.policy.low <= soc <= 1:
            self.resume_pending = False

        status = DiagnosticStatus(
            name='raphael/fleet_watchdog', hardware_id='movied',
            level=DiagnosticStatus.WARN if self.decision == BatteryDecision.HOLD else DiagnosticStatus.OK,
            message=self.decision.value,
            values=[KeyValue(key='stale_clouds', value=','.join(missing)),
                    KeyValue(key='battery_fresh', value=str(battery_fresh)),
                    KeyValue(key='dock_contact_fresh', value=str(dock_fresh)),
                    KeyValue(key='soc', value=str(soc))],
        )
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.diag.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = FleetWatchdog()
    try:
        if node.get_parameter('start_active').value:
            if node.trigger_configure() != TransitionCallbackReturn.SUCCESS:
                raise RuntimeError('watchdog startup configure failed')
            if node.trigger_activate() != TransitionCallbackReturn.SUCCESS:
                raise RuntimeError('watchdog startup activate failed')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
