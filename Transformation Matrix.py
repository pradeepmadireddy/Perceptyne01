import numpy as np
import math


def get_transformation_matrix(position, euler_angles):
    cam_pos = position
    cam_rot = euler_angles

    cam_rot_rad = [math.radians(rot) for rot in cam_rot]
    x_rad = cam_rot_rad[0]
    y_rad = cam_rot_rad[1]
    z_rad = cam_rot_rad[2]

    rot_z = np.identity(4)
    rot_z[0, 0] = math.cos(z_rad)
    rot_z[0, 1] = -math.sin(z_rad)
    rot_z[1, 0] = math.sin(z_rad)
    rot_z[1, 1] = math.cos(z_rad)

    rot_x = np.identity(4)
    rot_x[1, 1] = math.cos(x_rad)
    rot_x[1, 2] = -math.sin(x_rad)
    rot_x[2, 1] = math.sin(x_rad)
    rot_x[2, 2] = math.cos(x_rad)

    rot_y = np.identity(4)
    rot_y[0, 0] = math.cos(y_rad)
    rot_y[0, 2] = math.sin(y_rad)
    rot_y[2, 0] = -math.sin(y_rad)
    rot_y[2, 2] = math.cos(y_rad)

    xform = np.dot(rot_y, np.dot(rot_x, rot_z))
    xform[0:3, 3] = cam_pos

    return xform