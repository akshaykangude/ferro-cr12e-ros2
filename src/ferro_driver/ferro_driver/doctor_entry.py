"""ros2 run ferro_driver can_doctor [--expect "1:1,2,3;2:4,5,6"] - read-only CAN diagnosis (never enables)."""
import runpy
import sys


def main():
    sys.argv = [sys.argv[0]] + [a for a in sys.argv[1:] if not a.startswith("--ros-args")]
    runpy.run_module("ferro_driver.can_doctor", run_name="__main__")
