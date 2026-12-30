"""Initialize maintenance executables with the Gazebo clock by default."""
import sys

import rclpy


def init_simulation(args=None):
    # Put defaults first: later user/launch parameters and remappings still win.
    args = sys.argv if args is None else args
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true", "--", *args])
