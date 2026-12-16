from glob import glob
import os
from setuptools import find_packages, setup

package_name = "fpv_course_project"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.sdf")),
        (os.path.join("share", package_name, "models", "iris_with_lidar"), glob("models/iris_with_lidar/*")),
        (
            os.path.join("share", package_name, "models", "maze_fuel"),
            ["models/maze_fuel/model.config", "models/maze_fuel/model.sdf"],
        ),
        (
            os.path.join("share", package_name, "models", "maze_fuel", "media"),
            glob("models/maze_fuel/media/*"),
        ),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Oleksandr",
    maintainer_email="oleksandr@lpnu.ua",
    description="Autonomous UAV navigation course project (Variant 18: R04, Dijkstra 8-connected)",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mapper_node = fpv_course_project.mapper_node:main",
            "mission_node = fpv_course_project.mission_node:main",
        ],
    },
)
