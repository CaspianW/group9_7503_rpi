from setuptools import find_packages, setup

package_name = "jar_mission_control"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/mission.launch.py", "launch/online_mission.launch.py", "launch/prior_mission.launch.py"]),
        ("share/" + package_name + "/config", ["config/mission_params.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="JackandRos Team",
    maintainer_email="group@example.com",
    description="Autonomous game mission for the DASE7503 logistics robot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "mission_node = jar_mission_control.mission_node:main",
        ],
    },
)
