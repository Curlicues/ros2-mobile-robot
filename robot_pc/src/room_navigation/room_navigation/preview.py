"""Publish a static room search proposal for Foxglove."""
from math import atan2, cos, sin

from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from .dispatcher import load_rooms
from .viewpoints import plan_views


def room_markers(room, boundary, views):
    def marker(kind, index, color, size):
        item = Marker(ns=room, id=index, type=kind)
        item.header.frame_id = 'map'
        item.pose.orientation.w = 1.0
        item.scale.x, item.scale.y, item.scale.z = size
        item.color.r, item.color.g, item.color.b = color
        item.color.a = 1.0
        return item

    outline = marker(Marker.LINE_STRIP, 0, (0.0, 0.8, 1.0), (.03, .0, .0))
    outline.points = [Point(x=float(x), y=float(y), z=.03) for x, y in boundary + boundary[:1]]
    markers = [outline]
    for i, view in enumerate(views):
        color = (1.0, .65, .05) if i == 1 else (.3, 1.0, .4)
        arrow = marker(Marker.ARROW, 2*i+1, color, (.045, .10, .09))
        arrow.points = [Point(x=float(view.x), y=float(view.y), z=.07),
                        Point(x=float(view.x + .32*cos(view.yaw)),
                              y=float(view.y + .32*sin(view.yaw)), z=.07)]
        label = marker(Marker.TEXT_VIEW_FACING, 2*i+2, color, (.0, .0, .14))
        label.pose.position = Point(x=float(view.x), y=float(view.y), z=.24)
        label.text = str(i+1)
        markers.extend([arrow, label])
    return markers


class SearchPreview(Node):
    def __init__(self):
        super().__init__('room_preview')
        self.rooms = load_rooms(self.declare_parameter('rooms_file', '').value)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, '/mission/search_preview', qos)
        self.previous = None
        self.markers = MarkerArray()
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_timer(2.0, self.publish)

    def publish(self):
        if self.markers.markers:
            self.publisher.publish(self.markers)

    def on_map(self, msg):
        info = msg.info
        key = (msg.header.frame_id, info.origin, info.resolution, info.width, info.height, msg.data)
        if key == self.previous:
            return
        self.previous = key
        self.markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        self.markers.markers[0].header.frame_id = 'map'
        if (msg.header.frame_id != 'map' or info.resolution <= 0 or not msg.data
                or len(msg.data) != info.width * info.height):
            self.get_logger().error('Expected a valid occupancy grid in map')
            self.publish()
            return
        grid = np.asarray(msg.data).reshape(info.height, info.width)
        p, q = info.origin.position, info.origin.orientation
        origin = (p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        for room, spec in self.rooms.items():
            if 'boundary' not in spec:
                self.get_logger().warning(f'{room}: missing boundary')
                continue
            try:
                views = plan_views(grid, info.resolution, origin, spec['boundary'],
                                   spec['viewpoints']['arrival'])
                self.markers.markers.extend(room_markers(room, spec['boundary'], views))
            except (TypeError, ValueError) as error:
                self.get_logger().error(f'{room}: {error}')
                continue
            if views:
                self.get_logger().info(f'{room}: {len(views)} viewpoints')
            else:
                self.get_logger().warning(f'{room}: check arrival clearance on map')
        self.publish()


def main():
    rclpy.init()
    node = SearchPreview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
