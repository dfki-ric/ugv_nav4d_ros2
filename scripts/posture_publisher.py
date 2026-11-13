#!/usr/bin/env python3
"""Interactive fake-posture publisher for footprint testing.

Broadcasts the wheel/tool TF frames the footprint measurement uses, driven by
node parameters with ranges -- open rqt_reconfigure and you get SLIDERS to
"move the robot links manually":

    ros2 run ugv_nav4d_ros2 posture_publisher.py
    ros2 run rqt_reconfigure rqt_reconfigure   # select footprint_posture_publisher

Then watch /ugv_nav4d_ros2/footprint_real + wheelbase markers in RViz
follow the sliders, and press "Update footprint" in the operator panel to
make the planner adopt the pose.

WARNING: conflicts with robot_state_publisher publishing the same frames --
bench use only (planner without a robot/sim on the same domain).
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

# Generic defaults; override via the base_frame / wheel_frames / tool_frame
# parameters to match the planner's robot_frame, footprint_wheel_frames and
# footprint_extra_frames.
DEFAULT_BASE = 'base_link'
DEFAULT_WHEEL_FRAMES = ['wheel_fl_link', 'wheel_fr_link', 'wheel_rl_link', 'wheel_rr_link']
DEFAULT_TOOL_FRAME = 'tool_link'


def ranged(desc, lo, hi, step=0.01):
    return ParameterDescriptor(
        description=desc,
        floating_point_range=[FloatingPointRange(from_value=lo, to_value=hi, step=step)])


class PosturePublisher(Node):
    def __init__(self):
        super().__init__('footprint_posture_publisher')
        self.declare_parameter('base_frame', DEFAULT_BASE)
        # Wheel frames in the order front-left, front-right, rear-left, rear-right
        self.declare_parameter('wheel_frames', DEFAULT_WHEEL_FRAMES)
        # Tool/extra frame driven by tool_x/tool_y; '' = do not publish one
        self.declare_parameter('tool_frame', DEFAULT_TOOL_FRAME)
        self.base = self.get_parameter('base_frame').value
        self.wheel_frames = list(self.get_parameter('wheel_frames').value)
        if len(self.wheel_frames) != 4:
            raise ValueError('wheel_frames needs exactly 4 entries (fl, fr, rl, rr)')
        self.tool_frame = self.get_parameter('tool_frame').value
        self.declare_parameter('wheelbase', 4.86,
                               ranged('distance front<->rear wheel centers [m]', 2.0, 8.0))
        self.declare_parameter('track_width', 3.0,
                               ranged('distance left<->right wheel centers [m]', 1.0, 5.0))
        self.declare_parameter('wheelbase_center_x', 0.0,
                               ranged('x of the wheelbase midpoint relative to base_link [m]', -2.0, 2.0))
        self.declare_parameter('tool_x', 4.94,
                               ranged('tool frame x (boom extension) [m]', 0.0, 8.0))
        self.declare_parameter('tool_y', 0.0,
                               ranged('tool frame y (boom swing) [m]', -3.0, 3.0))
        # Fake localization: map -> base_link, so RViz (fixed frame map) can
        # display everything and the planner's pose lookup succeeds on the
        # bench. The sliders drive the robot around the map.
        self.declare_parameter('robot_x', 0.0,
                               ranged('robot x in map [m]', -50.0, 50.0))
        self.declare_parameter('robot_y', 0.0,
                               ranged('robot y in map [m]', -50.0, 50.0))
        self.declare_parameter('robot_yaw', 0.0,
                               ranged('robot yaw in map [rad]', -3.15, 3.15))
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            'Publishing fake posture TF; use rqt_reconfigure sliders to move the links.')

    POSTURE_PARAMS = ('wheelbase', 'track_width', 'wheelbase_center_x',
                      'tool_x', 'tool_y', 'robot_x', 'robot_y', 'robot_yaw')

    def snapped_params(self):
        """Read all posture parameters rounded to mm, and write the rounded
        value BACK for any that carry rqt-slider float noise (0.01 steps are
        not binary-representable). rqt_reconfigure refreshes its display from
        /parameter_events, so the spinbox shows the clean value too. Rounding
        is idempotent, so this converges after a single write-back."""
        values = {}
        writebacks = []
        for name in self.POSTURE_PARAMS:
            raw = self.get_parameter(name).value
            values[name] = round(raw, 3)
            if raw != values[name]:
                writebacks.append(Parameter(name, value=values[name]))
        if writebacks:
            self.set_parameters(writebacks)
        return values

    def tick(self):
        values = self.snapped_params()
        wheelbase = values['wheelbase']
        track = values['track_width']
        center = values['wheelbase_center_x']
        tool_x = values['tool_x']
        tool_y = values['tool_y']

        fl, fr, rl, rr = self.wheel_frames
        frames = {
            fl: (center + wheelbase / 2.0, track / 2.0),
            fr: (center + wheelbase / 2.0, -track / 2.0),
            rl: (center - wheelbase / 2.0, track / 2.0),
            rr: (center - wheelbase / 2.0, -track / 2.0),
        }
        if self.tool_frame:
            frames[self.tool_frame] = (tool_x, tool_y)
        now = self.get_clock().now().to_msg()
        for frame, (x, y) in frames.items():
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = self.base
            tf.child_frame_id = frame
            tf.transform.translation.x = float(x)
            tf.transform.translation.y = float(y)
            tf.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(tf)

        pose = TransformStamped()
        pose.header.stamp = now
        pose.header.frame_id = 'map'
        pose.child_frame_id = self.base
        pose.transform.translation.x = float(values['robot_x'])
        pose.transform.translation.y = float(values['robot_y'])
        yaw = float(values['robot_yaw'])
        pose.transform.rotation.z = math.sin(yaw / 2.0)
        pose.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_broadcaster.sendTransform(pose)


def main():
    rclpy.init()
    node = PosturePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
