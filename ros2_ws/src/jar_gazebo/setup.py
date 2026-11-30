from pathlib import Path

from setuptools import find_packages, setup

package_name = "jar_gazebo"
pkg_dir = Path(__file__).parent

data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
    ("share/" + package_name + "/config", [str(p) for p in (pkg_dir / "config").glob("*.yaml")]),
    ("share/" + package_name + "/worlds", [str(p) for p in (pkg_dir / "worlds").glob("*.sdf")]),
    ("share/" + package_name + "/launch", [str(p) for p in (pkg_dir / "launch").glob("*.py")]),
    ("share/" + package_name + "/qr_codes", [str(p) for p in (pkg_dir / "qr_codes").glob("*.png")]),
    ("share/" + package_name + "/maps", [str(p) for p in (pkg_dir / "maps").glob("*") if p.is_file()]),
    ("share/" + package_name + "/docs", [str(p) for p in (pkg_dir / "docs").glob("*.md")]),
]

# models/<model_name>/{model.sdf, model.config} keep their subdirectory
for model_dir in sorted((pkg_dir / "models").iterdir()):
    if not model_dir.is_dir():
        continue
    files = sorted(str(p) for p in model_dir.iterdir() if p.is_file())
    if files:
        data_files.append(("share/" + package_name + "/models/" + model_dir.name, files))
    for subdir in sorted(p for p in model_dir.rglob('*') if p.is_dir()):
        nested = [str(p) for p in subdir.iterdir() if p.is_file()]
        if nested:
            data_files.append(("share/" + package_name + "/models/" + str(subdir.relative_to(pkg_dir/'models')), nested))

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="JackandRos Team",
    maintainer_email="group@example.com",
    description="Gazebo simulation of the DASE7503 game field",
    license="MIT",
    entry_points={
        "console_scripts": [
            "generate_field = jar_gazebo.generate_field:main",
            "sim_rack_manager = jar_gazebo.sim_rack_manager:main",
            "eval_localization = jar_gazebo.eval_localization:main",
            "eval_mission = jar_gazebo.eval_mission:main",
            "sim_odom_drift = jar_gazebo.sim_odom_drift:main",
            "v8_board = jar_gazebo.v8_board:main",
        ],
    },
)
