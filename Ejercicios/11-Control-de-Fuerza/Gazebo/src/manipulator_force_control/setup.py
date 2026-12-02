from glob import glob
from setuptools import find_packages, setup

package_name = 'manipulator_force_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'PyYAML'],
    zip_safe=True,
    maintainer='IvanCS-Chenfu',
    maintainer_email='wiki@example.com',
    description='Control de fuerza en contacto con una mesa para SCARA, UR5e y Kinova Gen3.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'force_controller = manipulator_force_control.controller_node:main',
        'force_gui = manipulator_force_control.gui_node:main',
        'plot_force_log = manipulator_force_control.plot_log:main',
    ]},
)
