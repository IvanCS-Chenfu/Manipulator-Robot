from glob import glob
from os.path import isfile
from setuptools import setup

package_name = 'manipulator_mcd'
data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]
for folder in ['launch', 'config', 'worlds', 'urdf', 'license', 'hook', 'rviz']:
    for path in glob(folder + '/**/*', recursive=True):
        if isfile(path) and '__pycache__' not in path.split('/') and not path.endswith('.pyc'):
            data_files.append(('share/' + package_name + '/' + folder + '/' + path[len(folder) + 1:path.rfind('/')], [path]))
setup(name=package_name, version='0.1.0', packages=[package_name, package_name + '.xacro'],
      data_files=data_files, install_requires=['setuptools'], zip_safe=False,
      entry_points={'console_scripts': [
          'scene = manipulator_mcd.scene:main',
          'mcd_frames = manipulator_mcd.mcd_node:main',
      ]})
