#!/usr/bin/env python3
"""
export_urdf.py - write a plain, self-contained URDF of FERRO (for Isaac Sim, PyBullet, MuJoCo, Unity ...).

  ros2 run ferro_description export_urdf.py                       # -> ./ferro/ferro.urdf + meshes/
  ros2 run ferro_description export_urdf.py --isaac --ee gripper_2f --camera -o ~/isaac/ferro
  ros2 run ferro_description export_urdf.py --absolute -o /tmp/f   # absolute mesh paths, no copy

Default: meshes are copied next to the URDF and referenced relatively (meshes/visual/x.stl),
so the folder can be moved to Windows / Isaac Sim as is.
--isaac   ros2_control_mode:=isaac (TopicBasedSystem on /isaac_joint_commands + /isaac_joint_states),
          the Isaac URDF importer ignores <ros2_control>; build the ROS2 bridge graph in Isaac with the
          same topic names (see README) and run:  ros2 launch ferro_bringup isaac.launch.py
"""
import argparse
import os
import re
import shutil
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--out", default="ferro", help="output folder")
    ap.add_argument("--name", default="ferro.urdf")
    ap.add_argument("--ee", default="none")
    ap.add_argument("--camera", action="store_true")
    ap.add_argument("--isaac", action="store_true")
    ap.add_argument("--mode", default=None, help="ros2_control_mode (default none, or isaac with --isaac)")
    ap.add_argument("--absolute", action="store_true", help="absolute mesh paths, do not copy meshes")
    ap.add_argument("--file-uri", action="store_true", help="use file:// URIs (some tools need them)")
    ap.add_argument("xacro_args", nargs="*", help="extra xacro args key:=value")
    a = ap.parse_args([x for x in sys.argv[1:] if not x.startswith("--ros-args")])

    share = get_package_share_directory("ferro_description")
    mode = a.mode or ("isaac" if a.isaac else "none")
    cmd = ["xacro", os.path.join(share, "urdf", "ferro.urdf.xacro"), "ros2_control_mode:=" + mode,
           "ee:=" + a.ee, "camera:=" + ("true" if a.camera else "false")] + a.xacro_args
    urdf = subprocess.check_output(cmd, text=True)

    out = os.path.abspath(os.path.expanduser(a.out))
    os.makedirs(out, exist_ok=True)
    used = sorted(set(re.findall(r'package://ferro_description/([^"\']+)', urdf)))
    for rel in used:
        src = os.path.join(share, rel)
        if a.absolute:
            dst = src
        else:
            dst = os.path.join(out, rel)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copy2(src, dst)
        ref = dst if a.absolute else rel
        if a.file_uri:
            ref = "file://" + os.path.abspath(dst)
        urdf = urdf.replace("package://ferro_description/" + rel, ref)
    path = os.path.join(out, a.name)
    with open(path, "w") as f:
        f.write(urdf)
    print("wrote %s  (%d meshes, mode=%s, ee=%s, camera=%s)" % (path, len(used), mode, a.ee, a.camera))


if __name__ == "__main__":
    main()
