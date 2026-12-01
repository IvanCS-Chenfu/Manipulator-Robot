from glob import glob
from setuptools import find_packages, setup

package_name = "manipulator_cartesian_trajectory"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Wiki Manipulator-Robot",
    maintainer_email="wiki@example.com",
    description="Interpolación cartesiana y seguimiento articular por torque.",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "cartesian_planner = manipulator_cartesian_trajectory.planner_node:main",
            "cartesian_gui = manipulator_cartesian_trajectory.gui_node:main",
            "plot_cartesian_log = manipulator_cartesian_trajectory.plot_log:main",
        ],
    },
)
