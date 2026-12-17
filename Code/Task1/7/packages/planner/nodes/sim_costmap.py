"""Half-cell extension of the existing A* corridor in the Lab 7 simulation."""

from array import array
from copy import copy
import math

import cv2
import numpy as np
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid


EDGE_M = 0.025


def planning_costmap(source):
    meta = source.metadata
    if not math.isfinite(meta.resolution) or meta.resolution <= 0:
        raise ValueError("Invalid costmap resolution")
    if not meta.size_x or not meta.size_y or len(source.data) != meta.size_x * meta.size_y:
        raise ValueError("Invalid costmap dimensions")
    factor = max(1, math.ceil(meta.resolution / EDGE_M - 1.e-6))
    resolution = meta.resolution / factor
    coarse = np.asarray(source.data, dtype=np.uint8).reshape(meta.size_y, meta.size_x)
    fine = coarse.repeat(factor, axis=0).repeat(factor, axis=1)
    # Only the inscribed inflation band (253) bordering previously traversable
    # cells may become expensive traversable space. Keep walls and unknowns.
    distance = cv2.distanceTransform((fine >= 253).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    fine[(fine == 253) & (distance * resolution <= EDGE_M + 1.e-7)] = 252
    result = Costmap()
    result.header = source.header
    result.metadata = copy(meta)
    result.metadata.size_x *= factor
    result.metadata.size_y *= factor
    result.metadata.resolution = resolution
    result.data = array("B", fine.tobytes())
    return result


# Same conversion as Nav2 Costmap2DPublisher, including the RViz special colours.
_OCCUPANCY = np.array([0] + [1 + 97*(v-1)//251 for v in range(1,253)] + [99,100,-1], dtype=np.int8)


def display_grid(costmap):
    grid = OccupancyGrid()
    grid.header = costmap.header
    grid.info.resolution = costmap.metadata.resolution
    grid.info.width = costmap.metadata.size_x
    grid.info.height = costmap.metadata.size_y
    grid.info.origin = costmap.metadata.origin
    grid.data = array("b", _OCCUPANCY[np.asarray(costmap.data,dtype=np.uint8)].tobytes())
    return grid
