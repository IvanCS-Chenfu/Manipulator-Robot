import argparse
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import tempfile
import uuid
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_prefix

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
    parser.add_argument('--partition', default=f'MCD_scene_{uuid.uuid4().hex[:8]}')
    parser.add_argument('--headless', action='store_true', help='Ejecuta solo el servidor de Gazebo, sin GUI')
    args = parser.parse_args()
    share = get_package_share_directory('manipulator_mcd')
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
        joint_state_publisher = ET.SubElement(model_root, 'plugin', {
            'filename': 'gz-sim-joint-state-publisher-system',
            'name': 'gz::sim::systems::JointStatePublisher',
        })
        ET.SubElement(joint_state_publisher, 'topic').text = (
            f'/world/empty/model/{robot}/joint_state'
        )
        joint_teleport = ET.SubElement(model_root, 'plugin', {
            'filename': 'libmanipulator_gz_teleport.so',
            'name': 'manipulator_mci::JointTeleport',
        })
        ET.SubElement(joint_teleport, 'topic').text = (
            f'/world/empty/model/{robot}/mci_joint_positions'
        )
        pose_values = cfg.get('base_pose', [0.45, 0.0, 0.0, 0.0, 0.0, 3.14159265359])
        if len(pose_values) != 6:
            raise SystemExit('base_pose debe incluir x, y, z, roll, pitch, yaw')
        pose = ET.Element('pose')
        pose.text = ' '.join(f'{float(value):.12g}' for value in pose_values)
        model_root.insert(0, pose)
        world = ET.parse(Path(share) / 'worlds' / 'empty.sdf')
        world_element = world.getroot().find('world')
        gravity = cfg.get('simulation_gravity')
        if gravity is not None:
            if len(gravity) != 3:
                raise SystemExit('simulation_gravity debe contener tres componentes [gx, gy, gz]')
            gravity_element = world_element.find('gravity')
            if gravity_element is None:
                gravity_element = ET.SubElement(world_element, 'gravity')
            gravity_element.text = ' '.join(f'{float(value):.12g}' for value in gravity)
        world_element.append(model_root)
        scene = Path(temp) / 'intro.sdf'
        world.write(scene, encoding='utf-8', xml_declaration=True)
        env = os.environ.copy()
        env['GZ_PARTITION'] = args.partition
        teleport_prefix = get_package_prefix('manipulator_gz_teleport')
        env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(
            item for item in (str(Path(teleport_prefix) / 'lib'), env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')) if item
        )
        env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(str(Path(share) / 'urdf' / 'vendor' / p) for p in ('ur_description', 'kortex_description', 'robotiq_description')) + os.pathsep + env.get('GZ_SIM_RESOURCE_PATH', '')
        gui_config = Path(share) / 'worlds' / 'gazebo_gui.config'
        gazebo_command = [gz, 'sim', '-r']
        if args.headless:
            gazebo_command.append('-s')
        else:
            gazebo_command.extend(['--gui-config', str(gui_config)])
        gazebo = subprocess.Popen(
            [*gazebo_command, str(scene)],
            env=env,
            start_new_session=True,
        )
        try:
            gazebo.wait()
        except KeyboardInterrupt:
            pass
        finally:
            if gazebo.poll() is None:
                try:
                    os.killpg(gazebo.pid, signal.SIGINT)
                    gazebo.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(gazebo.pid, signal.SIGTERM)
                    try:
                        gazebo.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(gazebo.pid, signal.SIGKILL)
                        gazebo.wait()
                except ProcessLookupError:
                    pass

if __name__ == '__main__': main()
