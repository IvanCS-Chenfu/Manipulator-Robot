import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory

ROBOTS = {'scara_rrp': ('scara_rrp.urdf', '0 0 0 0 0 0'),
          'ur5e': ('ur5e.urdf.xacro', '0 0 0 0 0 0'),
          'kinova_gen3': ('kinova_gen3.urdf.xacro', '0 0 0 0 0 0')}

def expanded_urdf(share, robot):
    source = Path(share) / 'urdf' / 'robots' / ROBOTS[robot][0]
    if source.suffix == '.urdf':
        return source.read_text(encoding='utf-8')
    from . import xacro
    vendor = Path(share) / 'urdf' / 'vendor'
    roots = {'simulacion': Path(share), 'ur_description': vendor / 'ur_description',
             'kortex_description': vendor / 'kortex_description', 'robotiq_description': vendor / 'robotiq_description'}
    import ament_index_python.packages as aip
    aip.get_package_share_directory = lambda name: str(roots[name])
    mappings = {'end_effector': 'pusher', 'camera_enabled': 'false'}
    return xacro.process_file(str(source), mappings=mappings).toxml()

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    share = get_package_share_directory('manipulator_intro')
    cfg = yaml.safe_load(Path(args.config).read_text(encoding='utf-8')) or {}
    robot = cfg.get('robot') if isinstance(cfg, dict) else None
    if robot not in ROBOTS:
        raise SystemExit('Robot no válido. Opciones: ' + ', '.join(ROBOTS))
    gz = shutil.which('gz')
    if not gz:
        raise SystemExit('No se encuentra gz. Configura la instalación local de Gazebo Harmonic en PATH.')
    urdf = expanded_urdf(share, robot)
    for package in ('ur_description', 'kortex_description', 'simulacion'):
        folder = Path(share) / 'urdf' / 'vendor' / package
        if package == 'simulacion': folder = Path(share)
        urdf = urdf.replace('package://' + package + '/', str(folder) + '/')
    with tempfile.TemporaryDirectory(prefix='manipulator-intro-') as temp:
        urdf_path = Path(temp) / 'robot.urdf'
        sdf_path = Path(temp) / 'robot.sdf'
        urdf_path.write_text(urdf, encoding='utf-8')
        result = subprocess.run([gz, 'sdf', '-p', str(urdf_path)], check=True, text=True, capture_output=True)
        sdf_path.write_text(result.stdout, encoding='utf-8')
        model_root = ET.parse(sdf_path).getroot().find('model')
        if model_root is None: raise SystemExit('Gazebo no produjo un modelo SDF desde la descripción URDF.')
        model_root.set('name', robot)
        pose = ET.Element('pose'); pose.text = '0.45 0 0.76 0 0 3.14159265359'
        model_root.insert(0, pose)
        world = ET.parse(Path(share) / 'worlds' / 'empty_table.sdf')
        world.getroot().find('world').append(model_root)
        scene = Path(temp) / 'intro.sdf'
        world.write(scene, encoding='utf-8', xml_declaration=True)
        env = os.environ.copy()
        env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(str(Path(share) / 'urdf' / 'vendor' / p) for p in ('ur_description', 'kortex_description', 'robotiq_description')) + os.pathsep + env.get('GZ_SIM_RESOURCE_PATH', '')
        env.setdefault('GZ_PARTITION', 'manipulator_intro')
        gui_config = Path(share) / 'worlds' / 'gazebo_gui.config'
        # Start paused: these introductory scenes should preserve the model's
        # authored pose until a later exercise adds actuators and control.
        subprocess.run([gz, 'sim', '--gui-config', str(gui_config), str(scene)], env=env, check=False)

if __name__ == '__main__': main()
