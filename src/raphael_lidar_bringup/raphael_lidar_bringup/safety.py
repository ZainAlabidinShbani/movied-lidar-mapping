"""Display-only guard: our nodes must never command or re-localise the robot.

The live twin shares the robot's ROS graph. A publisher on any of these topics
could move the robot, release its drives or reset its localisation, so it is
refused when the publisher is created (after remapping), and launch files
reject remappings that point at them.
"""

from rclpy.node import Node


FORBIDDEN_TOPICS = frozenset({
    '/raphael/cmd_vel',
    '/raphael/teleop/cmd_vel',
    '/raphael/drive_train/cmd_vel',
    '/raphael/move_enable',
    '/raphael/initialpose',
})

# Any topic whose last name token is one of these is also refused, wherever it
# lives (for example /cmd_vel or /initialpose outside the /raphael namespace).
FORBIDDEN_BASENAMES = frozenset({'cmd_vel', 'move_enable', 'initialpose'})


class ForbiddenTopicError(RuntimeError):
    pass


def is_forbidden_topic(name):
    """True if a fully resolved topic name must never get a publisher from us."""
    normalised = '/' + str(name).strip().strip('/')
    return (normalised in FORBIDDEN_TOPICS
            or normalised.rsplit('/', 1)[-1] in FORBIDDEN_BASENAMES)


def check_publish_topic(name):
    if is_forbidden_topic(name):
        raise ForbiddenTopicError(
            f'Refusing to publish on {name!r}: the live twin is display-only')
    return name


def check_remappings(remappings):
    """Reject launch remappings whose target is a forbidden topic."""
    for source, target in remappings:
        if is_forbidden_topic(target) or is_forbidden_topic(source):
            raise ForbiddenTopicError(
                f'Remapping {source!r} -> {target!r} touches a robot command topic')
    return remappings


class DisplayOnlyNode(Node):
    """rclpy Node that refuses to create publishers on robot command topics."""

    def create_publisher(self, msg_type, topic, *args, **kwargs):
        check_publish_topic(self.resolve_topic_name(topic))
        return super().create_publisher(msg_type, topic, *args, **kwargs)
