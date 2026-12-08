"""Shared native raycasting kernels, independent of the model runtime."""
import numpy as np
from numba import jit

@jit(nopython=True)
def bresenham(start, end):
    """
    Implementation of Bresenham's line drawing algorithm with Numba optimization.
    """
    # setup initial conditions
    x1, y1 = start
    x2, y2 = end
    dx = x2 - x1
    dy = y2 - y1
    is_steep = abs(dy) > abs(dx)  # determine how steep the line is
    if is_steep:  # rotate line
        x1, y1 = y1, x1
        x2, y2 = y2, x2
    # swap start and end points if necessary and store swap state
    swapped = False
    if x1 > x2:
        x1, x2 = x2, x1
        y1, y2 = y2, y1
        swapped = True
    dx = x2 - x1  # recalculate differentials
    dy = y2 - y1  # recalculate differentials
    error = int(dx / 2.0)  # calculate error
    y_step = 1 if y1 < y2 else -1
    # iterate over bounding box generating points between start and end
    y = y1
    points = []
    for x in range(x1, x2 + 1):
        coord = [y, x] if is_steep else [x, y]
        points.append(coord)
        error -= abs(dy)
        if error < 0:
            y += y_step
            error += dx
    if swapped:  # reverse the list if the coordinates were swapped
        points.reverse()
    points = np.array(points)
    return points

@jit(nopython=True)
def get_bresenham_for_all_endpoints(robot_pos, end_points):
    bresenham_points_list = []
    for end_point in end_points:
        bresenham_points = bresenham(robot_pos, end_point)
        bresenham_points_list.append(bresenham_points)
    return bresenham_points_list

@jit(nopython=True)
def get_free_points(occupancy_grid, robot_pos, laser_range=10, num_laser=100, use_prob=False, hit_prob_thresh=1.0):
    assert hit_prob_thresh <= 1.0
    if use_prob == False and hit_prob_thresh < 1.0:
        raise ValueError("If use_prob is False, hit_prob_thresh must be 1.0")

    # Preallocate arrays for maximum possible size
    max_points = num_laser * laser_range
    free_points = np.empty((max_points, 2), dtype=np.int64)
    hit_points = np.empty((num_laser, 2), dtype=np.int64)
    actual_hit_points = np.empty((num_laser, 2), dtype=np.int64)

    free_idx, hit_idx, actual_hit_idx = 0, 0, 0

    orientation = np.linspace(0, 2*np.pi, num_laser)
    end_points = np.zeros((num_laser, 2), dtype=np.int64)
    end_points[:, 0] = robot_pos[0] + laser_range * np.cos(orientation)
    end_points[:, 1] = robot_pos[1] + laser_range * np.sin(orientation)

    bresenham_points_list = get_bresenham_for_all_endpoints(robot_pos, end_points)
    for endpoint_i, end_point in enumerate(end_points):

        accum_hit_prob = 0
        bresenham_points = bresenham_points_list[endpoint_i]

        for i in range(len(bresenham_points)):
            x, y = bresenham_points[i]
            if x < 1 or x >= occupancy_grid.shape[0]-1 or y < 1 or y >= occupancy_grid.shape[1]-1:
                if i != 0:
                    hit_points[hit_idx] = bresenham_points[i-1]
                    hit_idx += 1
                break

            # Define break condition
            should_break = False
            if use_prob:
                accum_hit_prob += occupancy_grid[x, y]
                if accum_hit_prob >= hit_prob_thresh:
                    should_break = True
            else:
                should_break = (occupancy_grid[x, y] == 1)

            if should_break:
                actual_hit_points[actual_hit_idx] = bresenham_points[i]
                actual_hit_idx += 1
                hit_points[hit_idx] = bresenham_points[i]
                hit_idx += 1
                break
            else:
                free_points[free_idx] = bresenham_points[i]
                free_idx += 1

                if i == len(bresenham_points) - 1:
                    hit_points[hit_idx] = end_point
                    hit_idx += 1
                    break

    # Trim arrays to actual size
    free_points = free_points[:free_idx]
    hit_points = hit_points[:hit_idx]
    actual_hit_points = actual_hit_points[:actual_hit_idx]

    return free_points, hit_points, actual_hit_points
