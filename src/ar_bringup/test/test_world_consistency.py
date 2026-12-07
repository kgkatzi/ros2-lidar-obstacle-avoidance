"""Static consistency checks between the Gazebo world (SDF), the lite simulator config (YAML), the URDF
and the ros_gz bridge configs. These catch the classic "I edited one file and forgot the other" bugs
without needing ROS or Gazebo."""
import ast
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.dirname(PKG)
TOL = 1e-6


def _sdf():
    return ET.parse(os.path.join(PKG, 'worlds', 'obstacle_world.sdf')).getroot()


def _urdf():
    return ET.parse(os.path.join(PKG, 'urdf', 'ar_robot.urdf')).getroot()


def _sim_params():
    with open(os.path.join(SRC, 'ar_sim_lite', 'config', 'lite_sim.yaml')) as f:
        return yaml.safe_load(f)['lite_sim']['ros__parameters']


def _floats(text):
    return [float(v) for v in text.split()]


def _models(world):
    return {m.get('name'): m for m in world.findall('model')}


def _pose(model):
    return _floats(model.find('pose').text)


def _box_size(model):
    return _floats(model.find('link/collision/geometry/box/size').text)


def _close(a, b):
    return len(a) == len(b) and all(abs(x - y) < TOL for x, y in zip(a, b))


def test_obstacles_in_sdf_match_lite_sim_yaml():
    world = _sdf().find('world')
    params = _sim_params()
    boxes, circles = [], []
    for name, model in _models(world).items():
        if name.startswith('obstacle_box'):
            cx, cy = _pose(model)[:2]
            sx, sy, _ = _box_size(model)
            boxes.append([cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2])
        elif name.startswith('obstacle_cyl'):
            cx, cy = _pose(model)[:2]
            r = float(model.find('link/collision/geometry/cylinder/radius').text)
            circles.append([cx, cy, r])
    yaml_boxes = [params['boxes'][i:i + 4] for i in range(0, len(params['boxes']), 4)]
    yaml_circles = [params['circles'][i:i + 3] for i in range(0, len(params['circles']), 3)]
    assert len(boxes) == len(yaml_boxes) and len(circles) == len(yaml_circles)
    for b in yaml_boxes:
        assert any(_close(b, s) for s in boxes), f'box {b} from YAML not found in SDF'
    for c in yaml_circles:
        assert any(_close(c, s) for s in circles), f'circle {c} from YAML not found in SDF'


def test_arena_walls_match_yaml_arena():
    world = _sdf().find('world')
    models = _models(world)

    def inner_face(name, axis, sign):
        pose = _pose(models[name])
        size = _box_size(models[name])
        return pose[axis] - sign * size[axis] / 2.0

    arena = [inner_face('wall_west', 0, -1), inner_face('wall_south', 1, -1),
             inner_face('wall_east', 0, +1), inner_face('wall_north', 1, +1)]
    # west wall: centre -5.1, half thickness 0.1 -> inner face -5.0 (centre - sign*half = -5.1 + 0.1)
    assert _close(arena, _sim_params()['arena']), arena


def test_robot_start_pose_and_geometry_match():
    world = _sdf().find('world')
    robot = _models(world)['ar_robot']
    x, y, z, _, _, yaw = _pose(robot)
    params = _sim_params()
    assert _close([x, y, yaw], params['initial_pose'])
    assert abs(z - params['wheel_radius']) < TOL, 'base_link must sit one wheel radius above ground'

    diff = {e.tag: e.text for e in robot.find("plugin[@name='ignition::gazebo::systems::DiffDrive']")}
    assert abs(float(diff['wheel_separation']) - params['wheel_separation']) < TOL
    assert abs(float(diff['wheel_radius']) - params['wheel_radius']) < TOL
    assert diff['frame_id'] == params['odom_frame']
    assert diff['child_frame_id'] == params['base_frame']

    sensor = robot.find('link/sensor')
    assert sensor.get('type') == 'gpu_lidar'
    assert sensor.find('ignition_frame_id').text == params['lidar_frame']
    rng = sensor.find('lidar/range')
    assert abs(float(rng.find('min').text) - params['scan_range_min']) < TOL
    assert abs(float(rng.find('max').text) - params['scan_range_max']) < TOL
    assert int(sensor.find('lidar/scan/horizontal/samples').text) == params['scan_samples']


def test_urdf_is_consistent_with_sdf_and_params():
    urdf = _urdf()
    links = {link.get('name') for link in urdf.findall('link')}
    joints = {j.get('name'): j for j in urdf.findall('joint')}
    children = set()
    for j in joints.values():
        parent, child = j.find('parent').get('link'), j.find('child').get('link')
        assert parent in links and child in links
        children.add(child)
    assert links - children == {'base_link'}, 'base_link must be the only root'

    params = _sim_params()
    assert params['lidar_frame'] in links and params['base_frame'] in links

    # Wheel joints: same names as in the SDF, y offset = +-separation/2, radius = wheel_radius.
    sdf_robot = _models(_sdf().find('world'))['ar_robot']
    sdf_joints = {j.get('name') for j in sdf_robot.findall('joint')}
    assert {'left_wheel_joint', 'right_wheel_joint'} <= sdf_joints
    assert {'left_wheel_joint', 'right_wheel_joint'} <= set(joints)
    for name, sign in (('left_wheel_joint', +1), ('right_wheel_joint', -1)):
        y = _floats(joints[name].find('origin').get('xyz'))[1]
        assert abs(y - sign * params['wheel_separation'] / 2.0) < TOL
    wheel = [link for link in urdf.findall('link') if link.get('name') == 'left_wheel_link'][0]
    assert abs(float(wheel.find('visual/geometry/cylinder').get('radius')) - params['wheel_radius']) < TOL

    # LiDAR height in URDF equals the sensor pose in the SDF.
    urdf_z = _floats(joints['lidar_joint'].find('origin').get('xyz'))[2]
    sdf_z = _floats(sdf_robot.find('link/sensor/pose').text)[2]
    assert abs(urdf_z - sdf_z) < TOL


def _bridge(name):
    with open(os.path.join(PKG, 'config', name)) as f:
        return yaml.safe_load(f)


@pytest.mark.parametrize('name,direction', [
    ('bridge_sensors.yaml', 'GZ_TO_ROS'), ('bridge_commands.yaml', 'ROS_TO_GZ')])
def test_bridge_configs_are_well_formed(name, direction):
    entries = _bridge(name)
    assert isinstance(entries, list) and entries
    for e in entries:
        assert {'ros_topic_name', 'gz_topic_name', 'ros_type_name', 'gz_type_name',
                'direction'} <= set(e)
        assert e['direction'] == direction
        assert e['ros_type_name'].count('/msg/') == 1
        assert e['gz_type_name'].startswith('ignition.msgs.')


def test_bridge_topics_match_the_sdf_names():
    world = _sdf().find('world')
    robot_name = 'ar_robot'
    assert robot_name in _models(world)
    world_name = world.get('name')
    sensors = {e['ros_topic_name']: e for e in _bridge('bridge_sensors.yaml')}
    commands = {e['ros_topic_name']: e for e in _bridge('bridge_commands.yaml')}

    assert sensors['/odom']['gz_topic_name'] == f'/model/{robot_name}/odometry'
    assert sensors['/tf']['gz_topic_name'] == f'/model/{robot_name}/tf'
    assert sensors['/joint_states']['gz_topic_name'] == \
        f'/world/{world_name}/model/{robot_name}/joint_state'
    assert commands['/cmd_vel']['gz_topic_name'] == f'/model/{robot_name}/cmd_vel'
    sdf_topic = _models(world)[robot_name].find('link/sensor/topic').text
    assert sensors['/scan']['gz_topic_name'] == '/' + sdf_topic


def test_launch_files_parse_and_reference_existing_files():
    for name in ('sim_gazebo.launch.py', 'sim_lite.launch.py'):
        ast.parse(open(os.path.join(PKG, 'launch', name)).read())
    for rel in ('urdf/ar_robot.urdf', 'worlds/obstacle_world.sdf', 'config/rviz/ar.rviz',
                'config/bridge_sensors.yaml', 'config/bridge_commands.yaml'):
        assert os.path.isfile(os.path.join(PKG, rel)), rel
    with open(os.path.join(PKG, 'config', 'rviz', 'ar.rviz')) as f:
        assert yaml.safe_load(f)['Visualization Manager']['Global Options']['Fixed Frame'] == 'odom'
