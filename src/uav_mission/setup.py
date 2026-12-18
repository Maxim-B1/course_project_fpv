from glob import glob

from setuptools import setup

package = "uav_mission"
share = f"share/{package}"

setup(
    name=package,
    version="1.0.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (share, ["package.xml"]),
        (f"{share}/config", glob("config/*")),
        (f"{share}/launch", glob("launch/*.py")),
        (f"{share}/rviz", glob("rviz/*")),
        (f"{share}/worlds", glob("worlds/*")),
        (f"{share}/models/iris_with_lidar", glob("models/iris_with_lidar/*")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "autopilot_bridge = uav_mission.autopilot_bridge:main",
        "mission_node = uav_mission.mission_node:main",
        "obstacle_spawner = uav_mission.obstacle_spawner:main",
        "snapshot_recorder = uav_mission.snapshot_recorder:main",
        "add_obstacle = uav_mission.obstacle_spawner:add_obstacle",
    ]},
)
