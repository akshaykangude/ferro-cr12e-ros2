"""FERRO SDK - high-level Python API for the FERRO (Honpine CR-12E) arm on ROS 2.

    from ferro_sdk import Ferro, Pose
"""
from ferro_sdk.robot import Ferro, FerroError, Motion, Pose, Result, quat_from_rpy, rpy_from_quat  # noqa: F401

__all__ = ["Ferro", "FerroError", "Motion", "Pose", "Result", "quat_from_rpy", "rpy_from_quat"]
__version__ = "1.0.0"
