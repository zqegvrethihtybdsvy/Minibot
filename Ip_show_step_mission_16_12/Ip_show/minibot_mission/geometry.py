"""Planar geometry in metres and radians."""

import math


rad = math.radians


def wrap(a):
    return (a + math.pi) % math.tau - math.pi


def limit(v, bound):
    return max(-bound, min(bound, v))


def rotate(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return c*x - s*y, s*x + c*y


def transform(pose, point):
    dx, dy = rotate(*point, pose[2])
    return pose[0] + dx, pose[1] + dy


def on_table(e, x, y):
    return e.TABLE_X_MIN_M <= x <= e.TABLE_X_MAX_M and e.TABLE_Y_MIN_M <= y <= e.TABLE_Y_MAX_M
