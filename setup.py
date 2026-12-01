from itertools import chain
import os

from setuptools import find_packages, setup


package_name = "fliftbot_sim"


def simulation_data_files():
    data_files = []
    for path, subdirs, files in chain.from_iterable(os.walk(d) for d in ["simulation"] if os.path.isdir(d)):
        subdirs[:] = [name for name in subdirs if name not in {"__pycache__", ".runtime", "experiments"}]
        install_dir = (
            os.path.join("share", package_name, "launch")
            if path == "simulation/launch"
            else os.path.join("share", package_name, path)
        )
        sources = [
            os.path.join(path, name)
            for name in files
            if not name.startswith(".")
            and not name.endswith((".pyc", ".pyo"))
            and name != "sensor_logging_experiment.launch.py"
            and os.path.isfile(os.path.join(path, name))
        ]
        if sources:
            data_files.append((install_dir, sources))
    return data_files


def replay_data_files():
    data_files = []
    for path, subdirs, files in chain.from_iterable(
        os.walk(d) for d in ["data"] if os.path.isdir(d)
    ):
        subdirs[:] = [name for name in subdirs if name not in {"__pycache__", ".runtime", "experiments"}]
        sources = [
            os.path.join(path, name) for name in files
            if not name.startswith(".")
            and os.path.isfile(os.path.join(path, name))
        ]
        if sources:
            data_files.append((os.path.join("share", package_name, path), sources))
    return data_files


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(where="src", exclude=["fliftbot_sim.experiments", "fliftbot_sim.experiments.*"]),
    package_dir={"": "src"},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ] + simulation_data_files() + replay_data_files(),
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "collect_lidar_frames = fliftbot_sim.collect_lidar_frames:main",
            "log_drive_path = fliftbot_sim.log_drive_path:main",
            "publish_tf_from_odom = fliftbot_sim.control.publish_tf_from_odom:main",
            "drive_explore_mission = fliftbot_sim.missions.drive_explore_mission:main",
            "pallet_transfer_mission = fliftbot_sim.missions.pallet_transfer_mission:main",
            "teleop_keyboard = fliftbot_sim.control.teleop_keyboard:main",
            "replay_drive_path = fliftbot_sim.control.replay_drive_path:main",
            "replay_drive_path_fixed = fliftbot_sim.control.replay_drive_path_fixed:main",
            "rear_pivot_cmd_vel = fliftbot_sim.control.rear_pivot_cmd_vel:main",
            "fork_lift_coupler = fliftbot_sim.control.fork_lift_coupler:main",
            "stereo_stitch = fliftbot_sim.control.stereo_stitch:main",
            "camera_mosaic = fliftbot_sim.camera_mosaic:main",
            "ceiling_camera_recorder = fliftbot_sim.ceiling_camera_recorder:main",
            "replay_real_encoder = fliftbot_sim.control.replay_real_encoder:main",
        ],
    },
    zip_safe=True,
    description="Gazebo simulation for Fliftbot",
    license="MIT",
)
