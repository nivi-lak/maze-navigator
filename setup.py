from setuptools import setup
import os
from glob import glob

PACKAGE_NAME = "bug2_maze_solver"

setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=[PACKAGE_NAME],
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + PACKAGE_NAME]),
        ("share/" + PACKAGE_NAME, ["package.xml"]),
        # Install launch files
        (os.path.join("share", PACKAGE_NAME, "launch"),
            glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="you",
    maintainer_email="you@example.com",
    description="Bug2 maze-solving algorithm for TurtleBot3 in ROS2",
    license="MIT",
    entry_points={
        "console_scripts": [
            "bug2_controller = bug2_maze_solver.bug2_controller:main",
        ],
    },
)
