from setuptools import setup

package_name = "jar_bringup"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/bringup.launch.py"]),
        ("share/" + package_name + "/config", ["config/camera.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="JackandRos Team",
    maintainer_email="group@example.com",
    description="Master bringup launch for the DASE7503 logistics robot",
    license="MIT",
    entry_points={"console_scripts": [
        "v8_serial_bridge = jar_bringup.v8_serial_bridge:main",
        "remote_control = jar_bringup.remote_control:main",
    ]},
)
