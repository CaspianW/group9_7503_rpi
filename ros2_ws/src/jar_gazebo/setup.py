from pathlib import Path

from setuptools import find_packages, setup

package_name = "jar_gazebo"
pkg_dir = Path(__file__).resolve().parent


def _rel_files(paths):
    return sorted(
        p.relative_to(pkg_dir).as_posix()
        for p in paths
        if p.is_file() and "__pycache__" not in p.parts and p.suffix != ".pyc"
    )


def _glob_rel(subdir, pattern):
    target = pkg_dir / subdir
    if not target.is_dir():
        return []
    return _rel_files(target.glob(pattern))


data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
]
for subdir, pattern in (
    ("config", "*.yaml"),
    ("worlds", "*.sdf"),
    ("launch", "*.py"),
    ("qr_codes", "*.png"),
    ("maps", "*"),
    ("docs", "*.md"),
):
    files = _glob_rel(subdir, pattern)
    if files:
        data_files.append(("share/" + package_name + "/" + subdir, files))

# models/<model_name>/{model.sdf, model.config} keep their subdirectory
models_root = pkg_dir / "models"
if models_root.is_dir():
    for model_dir in sorted(models_root.iterdir()):
        if not model_dir.is_dir() or model_dir.name == "__pycache__":
            continue
        files = _rel_files(model_dir.iterdir())
        if files:
            data_files.append(("share/" + package_name + "/models/" + model_dir.name, files))
        for subdir in sorted(p for p in model_dir.rglob("*") if p.is_dir() and "__pycache__" not in p.parts):
            nested = _rel_files(subdir.iterdir())
            if nested:
                rel_sub = subdir.relative_to(models_root).as_posix()
                data_files.append(("share/" + package_name + "/models/" + rel_sub, nested))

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
