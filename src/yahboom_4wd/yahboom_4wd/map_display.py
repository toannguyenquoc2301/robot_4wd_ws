"""Soften known map edges for RViz while retaining occupied and unknown cells."""

from copy import copy

import numpy as np
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def soften_map(values, width, height):
    grid = np.asarray(values, dtype=np.int16).reshape(height, width)
    known = grid >= 0
    samples = np.pad(np.where(known, grid, 0).astype(np.float32), 1)
    weights = np.pad(known.astype(np.float32), 1)
    total = np.zeros(grid.shape, dtype=np.float32)
    weight = np.zeros(grid.shape, dtype=np.float32)
    kernel = (1, 2, 1)
    for y, wy in enumerate(kernel):
        for x, wx in enumerate(kernel):
            factor = wy * wx
            total += factor * samples[y:y + height, x:x + width]
            weight += factor * weights[y:y + height, x:x + width]
    result = np.rint(total / np.maximum(weight, 1)).astype(np.int16)
    # Keep solid obstacles visible and leave the explored boundary in place.
    result[grid >= 65] = grid[grid >= 65]
    result[~known] = -1
    return result.astype(np.int8).ravel().tolist()


def planning_grid(message):
    """Subdivide cells without interpolating walls or changing map coordinates."""
    output = copy(message)
    output.info = copy(message.info)
    output.info.resolution *= .5
    output.info.width *= 2
    output.info.height *= 2
    grid = np.asarray(message.data, dtype=np.int8).reshape(message.info.height, message.info.width)
    output.data = grid.repeat(2, axis=0).repeat(2, axis=1).ravel().tolist()
    return output


class MapDisplay(Node):
    def __init__(self):
        super().__init__('map_display')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.planning = self.create_publisher(OccupancyGrid, '/map_planning', qos)
        self.output = self.create_publisher(OccupancyGrid, '/map_display', qos)
        self.create_subscription(OccupancyGrid, '/map', self.update, qos)

    def update(self, message):
        width, height = message.info.width, message.info.height
        if width == 0 or height == 0 or len(message.data) != width * height:
            return
        self.planning.publish(planning_grid(message))
        output = copy(message)
        output.data = soften_map(message.data, width, height)
        self.output.publish(output)


def main():
    rclpy.init()
    node = MapDisplay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
