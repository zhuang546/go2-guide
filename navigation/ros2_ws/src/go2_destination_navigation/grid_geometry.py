"""Coordinate transforms for a destination grid independent of map display rotation."""
import math


def grid_to_world(point, grid):
    yaw = float(grid.get('yaw_rad', 0))
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy = grid['origin']
    return (ox + c * point[0] - s * point[1], oy + s * point[0] + c * point[1])


def world_to_grid(point, grid):
    yaw = float(grid.get('yaw_rad', 0))
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = point[0] - grid['origin'][0], point[1] - grid['origin'][1]
    return (c * dx + s * dy, -s * dx + c * dy)


def rotate_grid(grid, clockwise_degrees, pivot):
    angle = -math.radians(clockwise_degrees)
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = grid['origin'][0] - pivot[0], grid['origin'][1] - pivot[1]
    return {**grid,
            'origin': [pivot[0] + c * dx - s * dy, pivot[1] + s * dx + c * dy],
            'yaw_rad': float(grid.get('yaw_rad', 0)) + angle,
            'rotation_pivot_world': list(pivot)}
