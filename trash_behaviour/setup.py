from glob import glob

from setuptools import find_packages, setup

package_name = "trash_behaviour"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TrashRobotEdge",
    maintainer_email="trashrobotedge@users.noreply.github.com",
    description="Behaviour tree (py_trees): search, approach, go home and charge, plus the lidar safety filter.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "behaviour = trash_behaviour.behaviour_node:main",
            "obstacle_detector = trash_behaviour.obstacle_detector:main",
            "safety_filter = trash_behaviour.safety_filter:main",
            "fake_battery = trash_behaviour.fake_battery:main",
            "fake_cans = trash_behaviour.fake_cans:main",
        ]
    },
)
