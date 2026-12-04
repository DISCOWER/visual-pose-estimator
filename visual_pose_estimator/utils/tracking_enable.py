"""
tracking_enable.py
------------------
Start/stop switch shared by all tracking nodes.

    /tracking/enable  (std_msgs/Bool, RELIABLE + TRANSIENT_LOCAL = latched)

  - rising edge  (False -> True): on_enable()  -- the node resets its state
  - falling edge (True -> False): on_disable() -- optional
  - parameter `autostart` (default True): start enabled without any message,
    so the tracking stack runs with nothing else on the robot.

Latched QoS: a node that starts late or respawns receives the last value
immediately. Publishers of /tracking/enable (UI, mission) must use
ENABLE_QOS as well, otherwise the value is not latched.
"""

from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                       QoSDurabilityPolicy)
from std_msgs.msg import Bool

ENABLE_TOPIC = '/tracking/enable'
ENABLE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1)


class TrackingEnable:
    """
    Create this at the END of the node's __init__ (after all state exists):
    with autostart=True, on_enable() is called immediately.
    """

    def __init__(self, node, on_enable, on_disable=None):
        self._node = node
        self._on_enable = on_enable
        self._on_disable = on_disable
        self.enabled = False

        node.declare_parameter('autostart', True)
        autostart = node.get_parameter('autostart').value

        self._sub = node.create_subscription(
            Bool, ENABLE_TOPIC, self._callback, ENABLE_QOS)

        node.get_logger().info(
            f'{ENABLE_TOPIC}: autostart={autostart}')
        if autostart:
            self._set(True)

    def _callback(self, msg: Bool):
        self._set(bool(msg.data))

    def _set(self, value: bool):
        if value and not self.enabled:
            self.enabled = True
            self._node.get_logger().info('Tracking ENABLED')
            self._on_enable()
        elif not value and self.enabled:
            self.enabled = False
            self._node.get_logger().info('Tracking DISABLED')
            if self._on_disable is not None:
                self._on_disable()
