"""
Tests for matt's SLAM class
"""

import modern_robotics as mr

import numpy as np
from scipy.spatial.transform import Rotation as R

from lib.printers import print_readable


def main() -> int:
    omega = np.pi

    rot = R.from_euler("y", omega).as_matrix()
    trans = np.array([1.0, 2.0, 0.0])
    print(rot)
    print(trans)

    T = mr.RpToTrans(rot, trans)

    adT = mr.Adjoint(T)

    V_a = np.array([0, 0, np.pi, 3, 4, 0]).reshape(-1, 1)

    V_out = adT @ V_a

    print_readable(V_out, "V_out")
    return 0


if __name__ == "__main__":
    import sys

    sys.exit(main())
