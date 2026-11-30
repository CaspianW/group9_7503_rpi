import os

from setuptools import setup

package_name = "jar_navigation"


def package_files(directory):
    paths = []
    for path, _, filenames in os.walk(directory):
        for filename in filenames:
            paths.append(os.path.join(path, filename))
    return paths


setup(
    name=package_name,
    version="1.0.0",
    packages=["jar_navigation"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch",
         package_files("launch")),
        ("share/" + package_name + "/config",
         package_files("config")),
        ("share/" + package_name + "/rviz",
         package_files("rviz")),
        ("share/" + package_name + "/maps",
         package_files("maps")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="JackandRos Team",
    maintainer_email="group@example.com",
    description="Nav2 configuration for the DASE7503 logistics robot",
    license="MIT",
    entry_points={
        "console_scripts": ["motion_supervisor = jar_navigation.supervisor:main",
                            "slam_scan_adapter = jar_navigation.slam_scan_adapter:main",
                            "self_filter_calibrator = jar_navigation.self_filter_calibrator:main",
                            "auto_mapper = jar_navigation.auto_mapper:main"],
    },
)
