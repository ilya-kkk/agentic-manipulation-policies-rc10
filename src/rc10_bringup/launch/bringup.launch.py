import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    tool = LaunchConfiguration('tool').perform(context)
    sim = mode == 'sim'
    description = Path(share('rc10_description'))
    urdf = description / 'urdf/rc10.urdf.xacro'
    config = Path(share('rc10_moveit_config')) / 'config'
    if tool == 'primitive':
        tool_file = description / 'urdf/tools/primitive_gripper.xacro'
        tcp_xyz = '0 0 0.095'
        semantic = config / 'rc10_primitive.srdf'
        execution = config / 'moveit_controllers_primitive.yaml'
        controllers = config / 'controllers_primitive.yaml'
    elif tool == 'pgc':
        tool_file = description / 'urdf/gripper.xacro'
        tcp_xyz = '0 0 0.1235'
        semantic = config / 'rc10.srdf'
        execution = config / 'moveit_controllers.yaml'
        controllers = config / ('controllers_pgc_effort.yaml' if sim else 'controllers.yaml')
    else:
        raise RuntimeError(f'unknown tool {tool}')
    perception = Path(share('rc10_perception')) / 'config'
    world = Path(share('rc10_simulation')) / 'worlds/workcell.sdf'
    builder = (MoveItConfigsBuilder('rc10', package_name='rc10_moveit_config')
               .robot_description(file_path=urdf, mappings={
                   'mode': mode, 'tool_file': str(tool_file), 'tcp_xyz': tcp_xyz,
                   'controllers_file': str(controllers),
                   'pgc_drive': 'effort' if sim and tool == 'pgc' else 'position'})
               .robot_description_semantic(file_path=str(semantic))
               .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'])
               .trajectory_execution(file_path=str(execution))
               .planning_scene_monitor(publish_robot_description_semantic=True))
    if sim:
        builder.sensors_3d(file_path=perception / 'sensors.yaml')
    moveit = builder.to_moveit_configs()
    clock = {'use_sim_time': sim}
    nodes = []

    def node(package, executable, args=None, params=None, **kw):
        nodes.append(Node(package=package, executable=executable, arguments=args or [],
                          parameters=[clock, *(params or [])], output='screen', **kw))

    node('robot_state_publisher', 'robot_state_publisher', params=[moveit.robot_description])
    if sim:
        nodes.append(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(urdf.parents[2])))
        plugin_dir = Path(share('rc10_description')).parents[1] / 'lib'
        base = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '/opt/ros/jazzy/lib')
        nodes.append(SetEnvironmentVariable(
            'GZ_SIM_SYSTEM_PLUGIN_PATH', os.pathsep.join((str(plugin_dir), base))))
        nodes.append(ExecuteProcess(cmd=['gz', 'sim', '-r', *([] if gui else ['-s', '--headless-rendering']), str(world)], output='screen'))
        node('ros_gz_sim', 'create', ['-world', 'workcell', '-name', 'rc10', '-topic', 'robot_description'])
        node('ros_gz_bridge', 'parameter_bridge', params=[{'config_file': str(perception / 'bridge.yaml')}])
        node('rc10_perception', 'optical_cloud.py')
        node('rc10_perception', 'follow_cameras')
        pose = ET.parse(world).findtext(".//model[@name='camera']/pose").split()
        for parent, child, values in [('world', 'camera_link', pose), ('camera_link', 'camera_optical_frame', ['0','0','0','-1.570796327','0','-1.570796327'])]:
            args = ['--frame-id', parent, '--child-frame-id', child]
            for flag, value in zip(['x','y','z','roll','pitch','yaw'], values):
                args.extend(['--'+flag, value])
            node('tf2_ros', 'static_transform_publisher', args, name='tf_'+child)
    else:
        node('controller_manager', 'ros2_control_node', params=[str(controllers)])
    node('controller_manager', 'spawner', ['joint_state_broadcaster','arm_controller','gripper_controller','--controller-manager-timeout','90'])
    node('moveit_ros_move_group', 'move_group', params=[moveit.to_dict(), {'octomap_resolution': 0.025,'octomap_frame':'world'}])
    node('rc10_collision_snapshot', 'check_snapshot',
         params=[moveit.robot_description, moveit.robot_description_semantic])
    node('rc10_examples', 'scene.py')
    if gui:
        node('rviz2', 'rviz2', ['-d',str(config / 'rc10.rviz')], params=[moveit.robot_description,moveit.robot_description_semantic,moveit.robot_description_kinematics,moveit.planning_pipelines])
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode',default_value='mock',choices=['mock','sim']),
                              DeclareLaunchArgument('gui',default_value='true',choices=['true','false']),
                              DeclareLaunchArgument('tool',default_value='pgc',choices=['pgc','primitive']),
                              OpaqueFunction(function=setup)])
