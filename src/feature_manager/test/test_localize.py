import math

from feature_manager import localize
from feature_manager.maps import read_png, write_png
import numpy as np

RES = 0.05


def l_shaped_room():
    """6 x 4 m room with a 2 x 2 m block cut out of one corner, so no pose looks alike."""
    grid = np.full((90, 130), localize.UNKNOWN, np.int8)
    grid[5:85, 5:125] = localize.OCCUPIED
    grid[6:84, 6:124] = localize.FREE
    grid[45:85, 85:125] = localize.OCCUPIED
    grid[45:84, 86:124] = localize.UNKNOWN
    return grid


def simulated_scan(grid, x, y, yaw, beams=360):
    points = []
    for i in range(beams):
        a = yaw + 2 * math.pi * i / beams
        for step in range(1, 400):
            r = step * RES / 2
            col, row = int((x + r * math.cos(a)) / RES), int((y + r * math.sin(a)) / RES)
            if grid[row, col] == localize.OCCUPIED:
                points.append((r * math.cos(a - yaw), r * math.sin(a - yaw)))
                break
    return np.array(points)


def test_finds_the_robot_in_an_l_shaped_room():
    grid = l_shaped_room()
    truth = (2.0, 1.5, math.radians(130))
    match = localize.localize(grid, RES, (0.0, 0.0), simulated_scan(grid, *truth))
    assert match.ok and not match.ambiguous
    assert math.hypot(match.x - truth[0], match.y - truth[1]) < 0.1
    assert abs(math.atan2(math.sin(match.yaw - truth[2]), math.cos(match.yaw - truth[2]))) < 0.05


def test_a_scan_from_elsewhere_is_rejected():
    grid = l_shaped_room()
    circle = [(3 * math.cos(a), 3 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 300)]
    assert not localize.localize(grid, RES, (0.0, 0.0), np.array(circle)).ok


def test_png_round_trip(tmp_path):
    image = (np.arange(35 * 17) % 256).astype(np.uint8).reshape(35, 17)
    write_png(tmp_path / 'map.png', image)
    assert np.array_equal(read_png(tmp_path / 'map.png'), image)
