from setuptools import find_packages, setup

package_name = "jar_qr_scanner"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/qr_scanner.launch.py"]),
        ("share/" + package_name + "/config", ["config/params.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="JackandRos Team",
    maintainer_email="group@example.com",
    description="QR code scanning for the DASE7503 logistics robot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "qr_scanner_node = jar_qr_scanner.qr_scanner_node:main",
        ],
    },
)
