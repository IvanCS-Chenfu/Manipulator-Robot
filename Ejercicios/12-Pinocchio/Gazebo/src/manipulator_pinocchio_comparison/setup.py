from setuptools import setup

package_name = "manipulator_pinocchio_comparison"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", ["config/comparison.yaml"]),
    ],
    scripts=["scripts/compare_models", "scripts/compare_control_logs"],
    install_requires=["setuptools"],
    zip_safe=False,
)
