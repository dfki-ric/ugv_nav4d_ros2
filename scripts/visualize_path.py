#! /bin/env python3
"""Draws the planned path in RViz, coloured by how each segment is driven.

The positions are spheres (with a thin line through them), so the path ends exactly where its last
pose is. Arrows (tail at the pose, pointing along its heading) are drawn only where the heading
says something the positions do not: at the start of each segment (cusps, where the driving
direction flips), at every pose of a point turn (the position stays, the heading rotates), and at
the final pose."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from ugv_nav4d_ros2.msg import LabeledPathArray

LABEL_COLORS = {
    'Forward':   (0.0, 1.0, 0.0, 1.0),  # Green
    'Backward':  (1.0, 0.0, 0.0, 1.0),  # Red
    'PointTurn': (0.0, 0.0, 1.0, 1.0),  # Blue
    'Lateral':   (1.0, 1.0, 0.0, 1.0),  # Yellow
}

SPHERE_DIAMETER = 0.12
LINE_WIDTH = 0.03
ARROW_LENGTH = 0.4
ARROW_SHAFT = 0.08
ARROW_HEAD = 0.16


def _color(rgba):
    c = ColorRGBA()
    c.r, c.g, c.b, c.a = rgba
    return c


class CombinedPathArrowPublisher(Node):
    def __init__(self):
        super().__init__('combined_path_arrow_publisher')
        self.subscription = self.create_subscription(
            LabeledPathArray,
            '/ugv_nav4d_ros2/labeled_path_segments',
            self.labeled_path_callback,
            10
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/ugv_nav4d_ros2/colored_path', 10)
        self.get_logger().info('CombinedPathArrowPublisher ready.')

    def labeled_path_callback(self, msg: LabeledPathArray):
        marker_array = MarkerArray()

        # Delete all previous markers first. An empty message means "clear the path" (planning
        # failed or the path was discarded); an empty MarkerArray would delete nothing.
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        if msg.paths:
            delete_marker.header.frame_id = msg.paths[0].header.frame_id
        marker_array.markers.append(delete_marker)
        if not msg.paths:
            self.marker_pub.publish(marker_array)
            self.get_logger().info('Received empty LabeledPathArray; cleared path markers.')
            return

        segments = [(p, l) for p, l in zip(msg.paths, msg.labels) if p.poses]
        # One fixed namespace per kind with unique ids. A namespace per marker made rviz persist
        # thousands of namespace toggles into every saved config file.
        for seg_idx, (path, label) in enumerate(segments):
            color = _color(LABEL_COLORS.get(label, (1.0, 1.0, 1.0, 1.0)))
            points = [Point(x=ps.pose.position.x, y=ps.pose.position.y, z=ps.pose.position.z)
                      for ps in path.poses]

            spheres = Marker()
            spheres.header = path.header
            spheres.ns = 'path_points'
            spheres.id = seg_idx
            spheres.type = Marker.SPHERE_LIST
            spheres.action = Marker.ADD
            spheres.pose.orientation.w = 1.0
            spheres.scale.x = spheres.scale.y = spheres.scale.z = SPHERE_DIAMETER
            spheres.color = color
            spheres.points = points
            marker_array.markers.append(spheres)

            if len(points) > 1:
                line = Marker()
                line.header = path.header
                line.ns = 'path_line'
                line.id = seg_idx
                line.type = Marker.LINE_STRIP
                line.action = Marker.ADD
                line.pose.orientation.w = 1.0
                line.scale.x = LINE_WIDTH
                line.color = color
                line.points = points
                marker_array.markers.append(line)

            last_segment = seg_idx == len(segments) - 1
            if label == 'PointTurn':
                arrow_indices = range(len(path.poses))
            else:
                arrow_indices = {0} | ({len(path.poses) - 1} if last_segment else set())
            for i in sorted(arrow_indices):
                arrow = Marker()
                arrow.header = path.header
                arrow.ns = 'path_arrows'
                arrow.id = seg_idx * 100000 + i
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.scale.x = ARROW_LENGTH
                arrow.scale.y = ARROW_SHAFT
                arrow.scale.z = ARROW_HEAD
                arrow.color = color
                arrow.pose = path.poses[i].pose  # tail at the pose, pointing along its heading
                marker_array.markers.append(arrow)

        self.marker_pub.publish(marker_array)
        self.get_logger().info(
            f'Published {len(marker_array.markers)} path markers for {len(segments)} segments '
            f'({", ".join(msg.labels)}).'
        )


def main(args=None):
    rclpy.init(args=args)
    node = CombinedPathArrowPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
