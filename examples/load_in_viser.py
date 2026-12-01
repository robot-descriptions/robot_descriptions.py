# SPDX-License-Identifier: Apache-2.0
#
# /// script
# dependencies = ["robot_descriptions", "viser", "yourdfpy"]
# ///

"""Load a robot description selected from the command line in viser.

This example requires viser and yourdfpy, which are installed by `pip install
viser yourdfpy`.
"""

import argparse

import numpy as np
import viser

from robot_descriptions.loaders.viser import load_robot_description

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", help="name of the robot description")
    args = parser.parse_args()

    server = viser.ViserServer()
    try:
        robot = load_robot_description(args.name, server)
    except ModuleNotFoundError:
        robot = load_robot_description(f"{args.name}_description", server)

    nb_joints = len(robot.get_actuated_joint_names())
    robot.update_cfg(np.zeros(nb_joints))
    print(f"Robot successfully loaded as {robot}")
    input("Press Enter to stop the viser server and terminate... ")
    server.stop()
