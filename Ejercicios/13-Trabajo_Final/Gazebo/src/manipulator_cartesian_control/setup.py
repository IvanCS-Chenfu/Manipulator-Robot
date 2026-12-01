from glob import glob
from os.path import isfile
from setuptools import setup

package_name = "manipulator_cartesian_control"
data_files = [
    ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
    (f"share/{package_name}", ["package.xml"]),
]
for folder in ("launch", "config"):
    for path in glob(f"{folder}/**/*", recursive=True):
        if isfile(path) and "__pycache__" not in path.split("/") and not path.endswith(".pyc"):
            data_files.append(
                (f"share/{package_name}/{folder}/{path[len(folder) + 1:path.rfind('/')]}" if "/" in path[len(folder) + 1:] else f"share/{package_name}/{folder}", [path])
            )

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={"console_scripts": [
        "cartesian_planner = manipulator_cartesian_control.planner_node:main",
        "cartesian_gui = manipulator_cartesian_control.gui_node:main",
        "torque_controller = manipulator_cartesian_control.controller_node:main",
        "plot_cartesian_control_log = manipulator_cartesian_control.plot_log:main",
    ]},
)
