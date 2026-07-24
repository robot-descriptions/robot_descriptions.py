# SPDX-License-Identifier: Apache-2.0
#
# /// script
# dependencies = ["robot_descriptions", "viser", "yourdfpy"]
# ///

"""Show a robot description selected from the command line in viser.

This example is equivalent to `python -m robot_descriptions show_in_viser`.
It requires viser and yourdfpy, optional dependencies that can be installed by
`pip install viser yourdfpy`.
"""

import argparse

from robot_descriptions.loaders.viser import show_robot_description

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", help="name of the robot description")
    parser.add_argument(
        "-p",
        "--port",
        type=int,
        default=8080,
        help="port used by the viser server",
    )
    args = parser.parse_args()

    try:
        show_robot_description(args.name, port=args.port)
    except ModuleNotFoundError:
        show_robot_description(f"{args.name}_description", port=args.port)
