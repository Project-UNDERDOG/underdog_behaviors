import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm
import yaml
from typing import NamedTuple
from geometry_msgs.msg import Point
from ament_index_python.packages import get_package_share_directory
from underdog_behaviors.mapper_helper import MapperHelper

# Define two dimensional vector and index types.
class Vector2(NamedTuple):
    """ A 2D vector. """
    x: float
    y: float
class Index2(NamedTuple):
    """ A 2D array index. """
    i: int
    j: int

def test_grid():
    """
    Plot the map grid.
    """
    share_dir = get_package_share_directory('underdog_behaviors')
    config_path = share_dir + '/config/map_config.yaml'
    with open(config_path, "r", encoding="utf-8") as file:
        map_params = yaml.safe_load(file)
    helper = MapperHelper(map_params)

    helper.camera_pos = Vector2(0.001, 0.001)
    helper.update_map([
        Point(x=0.5, y=1.0, z=0.3),
        Point(x=1.0, y=1.0, z=0.3),
        Point(x=1.0, y=0.0, z=0.3)
    ])

    helper.camera_pos = Vector2(0.99, -0.501)
    helper.update_map([
        Point(x=1.0, y=0.5, z=0.3)
    ])

    colors = ["#bfe3ff", '#ffffff', '#000000']
    cmap = ListedColormap(colors)
    bounds = [-1.5, -0.5, 0.5, 100.5]
    norm = BoundaryNorm(bounds, cmap.N)
    plt.imshow(helper.map_grid, origin='lower', cmap=cmap, norm=norm)
    plt.show()

test_grid()
