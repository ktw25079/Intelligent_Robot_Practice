"""Run the project stack with the ROBOTIS Nav2 / MoveIt servers."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

from ire_final_project.classroom import make_classroom
from ire_final_project.mission import load_profile
from ire_final_project.scene_objects import add_practice_entities, practice_entities


def build(context):
    profile = LaunchConfiguration('arena').perform(context)
    cfg = load_profile(profile)
    sim = cfg['simulation']
    at_b = LaunchConfiguration('at_b').perform(context).lower() == 'true'
    if at_b and sim:
        raise ValueError('at_b:=true expects a real bench profile with simulation: false')
    if cfg.get('classroom', {}).get('measured_grid') and os.environ.get('ROS_DOMAIN_ID') != '83':
        raise ValueError('use ROS_DOMAIN_ID=83 for the saved-field Gazebo simulation')
    calibrated_marker = bool(cfg.get('family')) and (cfg.get('marker_size') or 0.) > 0.
    if not calibrated_marker and not at_b:
        raise ValueError('measure and enter marker family and side length in the profile')
    map_path = LaunchConfiguration('map').perform(context)
    if not map_path and not sim and cfg.get('navigation_map'):
        profile_path = Path(profile)
        if not profile_path.is_file():
            profile_path = Path(get_package_share_directory('ire_final_project')) / 'config' / (profile + '.yaml')
        map_path = str((profile_path.parent / cfg['navigation_map']).resolve())
    mapping = LaunchConfiguration('mapping').perform(context).lower() == 'true'
    if mapping and not sim:
        raise ValueError('mapping mode in this launch expects a Gazebo arena')
    if 'classroom' in cfg:
        arena_map = Path(get_package_share_directory('ire_final_project')) / 'maps' / cfg.get('sim_map', 'classroom.yaml')
        if not map_path and not mapping:
            map_path = str(arena_map)
    if not at_b and not sim and not Path(map_path).is_file():
        raise ValueError('supply map:=/absolute/path/to/your_arena.yaml')

    def include(pkg, filename, **kwargs):
        file = Path(get_package_share_directory(pkg)) / 'launch' / filename
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(file)),
                                        launch_arguments=kwargs.items())

    tools = 'turtlebot3_home_service_challenge_tools'
    use_sim = 'true' if sim else 'false'
    def manipulation_nodes():
        nodes = [include(tools, 'move_group.launch.py', use_sim=use_sim)]
        if not at_b or context.launch_configurations.get('tracker', 'false').lower() == 'true':
            # The ROBOTIS actual-mode tracker subscribes to absolute /camera/*
            # names. The kit's bench camera can run under /ktw_sam2_bench.
            info_topic = cfg['camera_info']
            image_topic = info_topic.rsplit('/', 1)[0] + '/image_raw/compressed'
            nodes.append(Node(package='ire_final_project', executable='tracker', output='screen',
                              remappings=[] if sim else [('/camera/camera_info', info_topic),
                                                        ('/camera/image_raw/compressed', image_topic)],
                              parameters=[{'use_sim_time': sim, 'launch_mode': 'simulation' if sim else 'actual',
                                           'marker_size': float(cfg['marker_size']), 'family': cfg['family']}]))
        args = ['--profile', profile]
        if at_b:
            args.append('--at-b')
        nodes.append(Node(package='ire_final_project', executable='mission', output='screen',
                          arguments=args, parameters=[{'use_sim_time': sim}],
                          remappings=[('/scan', LaunchConfiguration('mission_scan').perform(context))]))
        return nodes

    if at_b:
        return manipulation_nodes()
    folder = TemporaryDirectory(prefix='ire_final_')

    def cleanup(context):
        folder.cleanup()
    parts = [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]
    if sim:
        # Gazebo translates the URDF package URI to model://. With isolated
        # colcon installs the official finger collision meshes need this root.
        description = Path(get_package_share_directory('turtlebot3_manipulation_description'))
        parts.append(AppendEnvironmentVariable('GAZEBO_MODEL_PATH', str(description.parent)))
        gazebo_pkg = 'turtlebot3_manipulation_gazebo'
        gazebo_dir = Path(get_package_share_directory(gazebo_pkg))
        urdf = ET.fromstring(xacro.process_file(str(gazebo_dir / 'urdf/turtlebot3_manipulation.urdf.xacro'),
                                                 mappings={'use_sim': 'true', 'prefix': ''}).toxml())
        if 'classroom' in cfg:
            # Gazebo diff_drive owns these wheel motors. ros2_control otherwise
            # holds unclaimed actuated joints at zero while diff_drive drives them.
            for side in ('left', 'right'):
                wheel = urdf.find(f"ros2_control/joint[@name='wheel_{side}_joint']")
                wheel.remove(wheel.find("command_interface[@name='velocity']"))
                # The upstream friction axis (local X) turns towards the floor
                # normal as a wheel rolls. Local Z is the wheel axle and stays
                # tangent to the floor, including when stopped beside a shelf.
                surface = urdf.find(f"gazebo[@reference='wheel_{side}_link']")
                surface.find('fdir1').text = '0 0 1'
        laser = urdf.find(".//sensor[@type='ray']/plugin")
        frame = laser.find('frame_name')
        if frame is None:
            frame = ET.SubElement(laser, 'frame_name')
        frame.text = 'base_scan'
        if cfg.get('sim_camera'):
            # Match the classroom robot's camera_ros 320x240 stream and its calibration.
            camera = urdf.find(".//sensor[@name='pi_camera']/camera")
            camera.find('horizontal_fov').text = str(cfg['sim_camera']['horizontal_fov'])
            camera.find('image/width').text = str(cfg['sim_camera']['width'])
            camera.find('image/height').text = str(cfg['sim_camera']['height'])
        # Thin STL contact surfaces slip in Gazebo Classic. Add flat contact
        # pads to the inner surfaces of the fingers, retaining the original meshes.
        for side, y in [('left', '-0.001'), ('right', '0.001')]:
            finger = urdf.find(f"link[@name='gripper_{side}_link']")
            pad = ET.SubElement(finger, 'collision', name=side + '_fingertip_pad')
            ET.SubElement(pad, 'origin', xyz=f'0.043 {y} 0', rpy='0 0 0')
            ET.SubElement(ET.SubElement(pad, 'geometry'), 'box', size='0.030 0.003 0.020')
        # Gazebo Classic's contact gripper stabilizes a held object after
        # sustained contact and releases it after contact ceases.
        gz = ET.SubElement(urdf, 'gazebo')
        gripper = ET.SubElement(gz, 'gripper', name='final_contact_gripper')
        ET.SubElement(gripper, 'palm_link').text = 'link5'
        for side in ('left', 'right'):
            ET.SubElement(gripper, 'gripper_link').text = f'gripper_{side}_link'
        check = ET.SubElement(gripper, 'grasp_check')
        for key, value in [('min_contact_count', 2), ('attach_steps', 1), ('detach_steps', 0)]:
            ET.SubElement(check, key).text = str(value)
        model = Path(folder.name) / 'robot.urdf'
        ET.ElementTree(urdf).write(model, encoding='utf-8', xml_declaration=False)
        world = ET.parse(gazebo_dir / 'worlds/turtlebot3_home_service_challenge.world')
        # The course shelves stay fixed during an attempt. In the recorded
        # upstream world they are kinematic links of non-static models, which
        # makes a shelf eligible for Gazebo's contact gripper. Keep their link
        # poses from the model definitions and drop their saved dynamic states.
        if 'classroom' in cfg:
            pick_shift = float(LaunchConfiguration('pick_shift').perform(context))
            room = LaunchConfiguration('practice_room').perform(context)
            make_classroom(world.find('world'), cfg, pick_shift,
                           float(LaunchConfiguration('place_shift').perform(context)), wide_b_shelf=room == 'B',
                           grid_map=arena_map if cfg['classroom'].get('measured_grid') else None,
                           practice_room=room)
            if room and not mapping:
                if room not in ('A', 'B'):
                    raise ValueError('practice_room must be A or B')
                slots = [int(i) for i in LaunchConfiguration('practice_sites').perform(context).split()]
                if slots and (len(set(slots)) != 2 or len(slots) != 2 or not set(slots) <= {1, 2, 3}):
                    raise ValueError('expected two different practice_sites between 1 and 3')
                swap = LaunchConfiguration('practice_swap').perform(context) == '1'
                entities = practice_entities(cfg['classroom'], room, pick_shift, swap, slots,
                                             float(LaunchConfiguration('b_left').perform(context)),
                                             float(LaunchConfiguration('b_right').perform(context)))
                add_practice_entities(world.find('world'), entities)
        else:
            saved = world.find('world/state')
            for name in ('object_stand', 'unit_stand_1', 'unit_stand_1_1'):
                world.find(f"world/model[@name='{name}']/static").text = '1'
                saved.remove(saved.find(f"model[@name='{name}']"))
        state = ET.SubElement(world.find('world'), 'plugin', name='final_world_state',
                              filename='libgazebo_ros_state.so')
        ET.SubElement(ET.SubElement(state, 'ros'), 'namespace').text = '/final_sim'
        ET.SubElement(state, 'update_rate').text = '10'
        snapshot = LaunchConfiguration('world_snapshot').perform(context)
        world_path = Path(snapshot) if snapshot else Path(folder.name) / 'project.world'
        world.write(world_path, encoding='utf-8', xml_declaration=True)
        if snapshot:
            world_path.with_name('field_profile.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
        start_x, start_y, start_yaw = cfg.get('start', [0., 0., 0.])
        spawn = Node(package='gazebo_ros', executable='spawn_entity.py',
                     arguments=['-entity', 'turtlebot3_manipulation_system', '-file', str(model),
                                '-x', str(start_x), '-y', str(start_y), '-Y', str(start_yaw)],
                     output='screen')
        if 'classroom' in cfg:
            # gazebo_ros2_control reads this description from robot_state_publisher.
            # Publish the same model that we spawn, keeping the kit's controllers.
            description_node = Node(package='robot_state_publisher', executable='robot_state_publisher',
                                    parameters=[{'robot_description': ET.tostring(urdf, encoding='unicode'),
                                                 'use_sim_time': True}])
            controllers = Node(package='controller_manager', executable='spawner',
                               arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                                          'imu_broadcaster', '-c', '/controller_manager'], output='screen')
            parts += [description_node, RegisterEventHandler(OnProcessExit(target_action=spawn,
                                                                           on_exit=[controllers]))]
        else:
            parts.append(include(gazebo_pkg, 'base.launch.py', start_rviz='false', use_sim='true'))
        parts += [include('gazebo_ros', 'gazebo.launch.py', gui=LaunchConfiguration('gui'),
                          world=str(world_path)), spawn]
        if mapping:
            parts.append(include('turtlebot3_manipulation_cartographer', 'cartographer.launch.py',
                                 use_sim='true', start_rviz=LaunchConfiguration('rviz')))
            return parts
    share = Path(get_package_share_directory(tools))
    nav_args = dict(use_sim=use_sim, start_rviz=LaunchConfiguration('rviz'),
                    map_yaml_file=map_path or str(share / 'map/map.yaml'),
                    params_file=str(share / 'param/turtlebot3_hsc.yaml'))
    # The field profile can select the controller tested in the classroom model.
    if cfg.get('nav_controller', 'rpp' if sim and 'classroom' in cfg else 'dwb') == 'rpp':
        # DWB repeatedly stalled while turning away from the partition.
        # Follow the global route around it, then let camera docking take over.
        params = yaml.safe_load(Path(nav_args['params_file']).read_text())
        controller = params['controller_server']['ros__parameters']
        controller['general_goal_checker']['xy_goal_tolerance'] = .12
        controller['progress_checker']['required_movement_radius'] = .15
        controller['FollowPath'] = {
            'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'desired_linear_vel': .22, 'lookahead_dist': .40,
            'rotate_to_heading_angular_vel': .75, 'use_collision_detection': True,
        }
        # The 0.281 x 0.306 m base has its axle 0.0765 m behind the front, so its
        # rear corners sweep a 0.255 m circle when it turns in place; with the
        # kit's 0.22 m circle a recovery turn passed 1.2 cm from an obstacle in
        # Gazebo, and a 0.26 m circle no longer fits between two obstacle sites.
        # The polygon also covers the payload carried 3-5 cm ahead of the base.
        # The global inflation matches the 0.30 m used in every Gazebo test.
        for name in ('local_costmap', 'global_costmap'):
            costmap = params[name][name]['ros__parameters']
            costmap.pop('robot_radius', None)
            costmap['footprint'] = '[[0.13, 0.155], [0.13, -0.155], [-0.21, -0.155], [-0.21, 0.155]]'
            costmap['inflation_layer']['inflation_radius'] = .30
        # 12-07 real course: every observation pose turns to its mapped shelf/tag after arrival,
        # so the profile may drop Nav2's final in-place turn (it oscillated on ~3 Hz odometry and
        # tripped 'Failed to make progress' three times at A, ~30 s) and speed the follower up.
        overrides = cfg.get('nav_overrides') or {}
        controller['general_goal_checker'].update(overrides.get('goal_checker') or {})
        controller['FollowPath'].update(overrides.get('FollowPath') or {})
        # 12-09 13:11 real: with the 0.30 m inflation the divider gap on the A->C leg was costly all the
        # way across (about 176/253 mid-gap), RPP turned and drove back and forth there for ~70 s. The
        # polygon footprint and RPP collision checking still guard the base; only the soft cost shrinks.
        inflation = overrides.get('inflation') or {}
        for name in ('local_costmap', 'global_costmap'):
            params[name][name]['ros__parameters']['inflation_layer'].update(inflation)
        # 12-12 real: the Pi power-bank cable swung into the LiDAR plane ~5 cm behind the base; marked as an
        # obstacle on the footprint it made RPP report 'collision ahead' 148 times (12-09 13:30: 6) and the
        # via->C leg took 42-118 s instead of 13 s. Beams shorter than this never mark the costmaps.
        obstacle = overrides.get('obstacle') or {}
        for name in ('local_costmap', 'global_costmap'):
            for layer_name in ('obstacle_layer', 'voxel_layer'):  # local uses voxel_layer, global obstacle_layer
                layer = params[name][name]['ros__parameters'].get(layer_name) or {}
                if 'scan' in layer:
                    layer['scan'].update(obstacle)
        params_file = Path(folder.name) / 'classroom_nav.yaml'
        params_file.write_text(yaml.safe_dump(params))
        nav_args['params_file'] = str(params_file)
    rewrites = {}
    if sim:
        rewrites['global_costmap.global_costmap.ros__parameters.inflation_layer.inflation_radius'] = '0.30'
    if cfg.get('allow_unknown') is False:
        rewrites['planner_server.ros__parameters.GridBased.allow_unknown'] = 'false'
    if rewrites:
        nav_args['params_file'] = RewrittenYaml(
            source_file=nav_args['params_file'], root_key='',
            param_rewrites=rewrites, convert_types=True)
    parts.append(include(tools, 'navigation2.launch.py', **nav_args))
    parts.extend(manipulation_nodes())
    return parts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arena', default_value='sim'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('mapping', default_value='false'),
        DeclareLaunchArgument('at_b', default_value='false', choices=['true', 'false'],
                              description='Real B table: perception, docking and lift only; no map or navigation'),
        DeclareLaunchArgument('world_snapshot', default_value='',
                              description='Write and launch this generated SDF for simulation replay'),
        DeclareLaunchArgument('practice_room', default_value=''),
        DeclareLaunchArgument('practice_sites', default_value=''),
        DeclareLaunchArgument('practice_swap', default_value='0'),
        DeclareLaunchArgument('b_left', default_value='0.06'),
        DeclareLaunchArgument('b_right', default_value='0.06'),
        DeclareLaunchArgument('pick_shift', default_value='0.0', description='Lateral A target offset (m); field A moves its whole box'),
        DeclareLaunchArgument('place_shift', default_value='0.0', description='Lateral C marker offset (m); field C moves its whole box'),
        DeclareLaunchArgument('mission_scan', default_value='/scan', description='LiDAR topic of the mission node'),
        DeclareLaunchArgument('tracker', default_value='false', choices=['true', 'false'],
                              description='with at_b: also run the marker tracker (A practice: start A --at-a)'),
        OpaqueFunction(function=build),
    ])
