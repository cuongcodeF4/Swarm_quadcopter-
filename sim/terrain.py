"""The simulated ground: a known height function, so that a LiDAR map can be checked against it.

x is metres east and y metres north of the launch point; height 0 is the launch point.
"""

import pathlib
import sys

import numpy as np

X = np.arange(-150.0, 151.0)
Y = np.arange(-50.0, 251.0)


def height(x, y):
    hills = (
        3 * np.sin(x / 19) * np.cos(y / 23)
        + 2 * np.sin((x + y) / 14)
        + 6 * np.exp(-((x - 30) ** 2 + (y - 80) ** 2) / 800)
    )
    # Flat around the launch point, then blend into the hills.
    t = np.clip((np.hypot(x, y) - 10) / 25, 0, 1)
    return hills * t * t * (3 - 2 * t)


def write_obj(path):
    """Write the ground as a triangle mesh with a 1 m grid."""
    x, y = np.meshgrid(X, Y)
    z = height(x, y)
    slope_y, slope_x = np.gradient(z)
    normals = np.dstack([-slope_x, -slope_y, np.ones_like(z)])
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)

    index = np.arange(1, z.size + 1).reshape(z.shape)
    a, b = index[:-1, :-1].ravel(), index[:-1, 1:].ravel()
    c, d = index[1:, 1:].ravel(), index[1:, :-1].ravel()
    faces = np.vstack([np.column_stack([a, b, c]), np.column_stack([a, c, d])])
    with open(path, "w") as file:
        np.savetxt(file, np.column_stack([x.ravel(), y.ravel(), z.ravel()]), "v %.3f %.3f %.4f")
        np.savetxt(file, normals.reshape(-1, 3), "vn %.4f %.4f %.4f")
        np.savetxt(file, np.repeat(faces, 2, axis=1), "f %d//%d %d//%d %d//%d")


if __name__ == "__main__":
    target = pathlib.Path(sys.argv[1])
    target.parent.mkdir(parents=True, exist_ok=True)
    write_obj(target)
