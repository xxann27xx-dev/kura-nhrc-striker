# coding: utf8

import launch
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def handle_configuration(context, *args, **kwargs):
    # 通过 launch 参数 vision_config_path 获取目录（可覆盖）
    vision_config_dir = context.perform_substitution(LaunchConfiguration('vision_config_path'))
    vision_config_file = os.path.join(vision_config_dir, 'vision.yaml')
    vision_config_local_file = os.path.join(vision_config_dir, 'vision_local.yaml')

    config_path = os.path.join(os.path.dirname(__file__), '../config')
    config_file = os.path.join(config_path, 'config.yaml') 
    config_local_file = os.path.join(config_path, 'config_local.yaml') 

    behavior_trees_dir = os.path.join(os.path.dirname(__file__), '../behavior_trees')
    def make_tree_path(name):
        if not name.endswith('.xml'):
            name += '.xml'
        return os.path.join(behavior_trees_dir, name)
    tree = context.perform_substitution(LaunchConfiguration('tree'))
    tree_path = make_tree_path(tree)

    # 这里的 config 覆盖 config_file 中相同字段(如有) 用于在 launch 时快速指定参数, 而不需要频繁修改 config.yaml
    config = {
            # 加载哪个行为树文件
            "tree_file_path": tree_path,
            "vision_config_path": vision_config_file,
            "vision_config_local_path": vision_config_local_file,
    }

    for argument, parameter in [('team_id', 'game.team_id'), ('gc_ip', 'game_control_ip')]:
        value = LaunchConfiguration(argument).perform(context).strip()
        if argument == 'gc_ip' or value:
            config[parameter] = int(value) if argument == 'team_id' else value
    config['agent_mode'] = LaunchConfiguration('agent_mode').perform(context).lower() in ('true', '1')
    model = LaunchConfiguration('robot_model').perform(context).strip().upper()
    if model:
        if model != 'T1':
            raise RuntimeError('Only T1 height override is defined; omit robot_model to keep configured height')
        config['robot.robot_height'] = 1.12

    profile = context.perform_substitution(LaunchConfiguration('profile')).strip()
    profiles = {
        'goalkeeper': {
            'game.player_role': 'goal_keeper',
            'game.player_id': 1,
        },
        'striker': {
            'game.player_role': 'striker',
            'game.player_id': 3,
        },
    }
    if profile:
        if profile not in profiles:
            raise RuntimeError(f"Unknown profile '{profile}'. Expected one of: {', '.join(profiles)}")
        config.update(profiles[profile])

    role = context.perform_substitution(LaunchConfiguration('role'))
    if not role == '':
        config['game.player_role'] = role

    player_id = context.perform_substitution(LaunchConfiguration('player_id')).strip()
    if player_id:
        config['game.player_id'] = int(player_id)

    sim = context.perform_substitution(LaunchConfiguration('sim'))
    if sim in ['true', 'True', '1']:
        config['use_sim_time'] = True

    disableLog = context.perform_substitution(LaunchConfiguration('disable_log'))
    if disableLog in ['true', 'True', '1']:
        config['rerunLog.enable_file'] = False
        config['rerunLog.enable_tcp'] = False

    disableCom = context.perform_substitution(LaunchConfiguration('disable_com'))
    if disableCom in ['true', 'True', '1']:
        config['enable_com'] = False

    enable_whistle = context.perform_substitution(LaunchConfiguration('enable_whistle'))
    if enable_whistle in ['true', 'True', '1']:
        config['whistle.enable'] = True
    else:
        config['whistle.enable'] = False

    return [
        Node(
            package ='brain',
            executable='brain_node',
            output='screen',
            parameters=[
                config_file,
                config_local_file,
                config
            ]
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('team_id', default_value=os.environ.get('KURA_TEAM_ID', '')),
        DeclareLaunchArgument('gc_ip', default_value=os.environ.get('KURA_GC_IP', ''), description='Empty: learn from validated receiver'),
        DeclareLaunchArgument('agent_mode', default_value='false', description='App owns state instead of referee'),
        DeclareLaunchArgument('robot_model', default_value='', description='T1 sets height 1.12; empty keeps current robot config'),
        DeclareLaunchArgument(
            'vision_config_path',
            default_value=os.environ.get('KURA_VISION_CONFIG_DIR', os.path.join(get_package_share_directory('vision'), 'config')),
            description='Directory containing vision.yaml and vision_local.yaml'
        ),
        # 需要可以通过 ros2 launch brain launch.py param:=value 形式提供的参数, 需要在这里用 DeclarelaunchArgument 声明, 然后在 handle_configuration 处理
        DeclareLaunchArgument(
            'tree', 
            default_value='game.xml',
            description='Specify behavior tree file name. DO NOT include full path, file should be in src/brain/config/behavior_trees'
        ),
        DeclareLaunchArgument(
            'role', 
            default_value='',
            description='如果需要覆盖 config.yaml 中的 game.player_role, 可以在 launch 时指定参数 role:=striker'
        ),
        DeclareLaunchArgument(
            'profile',
            default_value='',
            description='Set a robot profile. Supported values: goalkeeper, striker'
        ),
        DeclareLaunchArgument(
            'player_id',
            default_value='',
            description='Override config.yaml game.player_id, for example player_id:=1'
        ),
        DeclareLaunchArgument(
            'sim', 
            default_value='false',
            description='是否在仿真中'
        ),
        DeclareLaunchArgument(
            'disable_log', 
            default_value='false',
            description='强制禁用在文件中记录日志'
        ),
        DeclareLaunchArgument(
            'disable_com', 
            default_value='false',
            description='强制禁用开启通信'
        ),
        DeclareLaunchArgument(
            'enable_whistle',
            default_value='true',
            description='Enable whistle subscription logic in brain'
        ),
        OpaqueFunction(function=handle_configuration) # 转到 handle_configuration 中继续处理
    ])
