"""Перетворення повідомлень ROS 2 у внутрішні структури."""
from uav_nav.core.grid import GridMap


def occupancy_to_grid_map(msg) -> GridMap:
    """nav_msgs/OccupancyGrid -> GridMap."""
    info = msg.info
    return GridMap.from_flat(
        info.width, info.height, info.resolution,
        info.origin.position.x, info.origin.position.y, msg.data)
