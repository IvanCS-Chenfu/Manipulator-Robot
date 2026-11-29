from glob import glob
from os.path import isfile
from setuptools import setup

package_name = "manipulator_mci"
data_files = [
    ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
    (f"share/{package_name}", ["package.xml"]),
]
for folder in ("config", "launch", "docs"):
    for path in glob(f"{folder}/**/*", recursive=True):
        if isfile(path) and "__pycache__" not in path.split("/") and not path.endswith(".pyc"):
            parent = path[len(folder) + 1:path.rfind("/")]
            destination = f"share/{package_name}/{folder}"
            if parent:
                destination = f"{destination}/{parent}"
            data_files.append((destination, [path]))

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={"console_scripts": ["mci = manipulator_mci.mci_node:main"]},
)
