from glob import glob
from os.path import isfile
from setuptools import setup

package_name = "manipulator_gz_scene"
data_files = [
    ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
    (f"share/{package_name}", ["package.xml"]),
]
for folder in ("urdf", "worlds", "license", "hook"):
    for path in glob(f"{folder}/**/*", recursive=True):
        if isfile(path) and "__pycache__" not in path.split("/") and not path.endswith(".pyc"):
            relative = path[len(folder) + 1:]
            data_files.append((f"share/{package_name}/{folder}/{relative.rpartition('/')[0]}", [path]))

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, package_name + ".xacro"],
    data_files=data_files,
    install_requires=["setuptools", "PyYAML"],
    zip_safe=False,
    scripts=["scripts/scene"],
)
