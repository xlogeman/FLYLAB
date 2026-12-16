import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node

_package_path = get_package_share_directory('perfect_drone_sim')
default_rviz_config_path = os.path.join(_package_path, 'rviz2', 'top_down.rviz')

perfect_drone_sim_config_name = 'click.yaml'
super_config_name = 'click_smooth_ros2.yaml'


def launch_setup(context, *args, **kwargs):
    # 状态板输出终端 (flylab 定制): ros2 launch 给节点 stdout 的管道上 isatty
    # 恒为假, 状态板无法在管道上原位刷新表格. 默认把 launch 进程自身所在的
    # 终端设备 (/dev/pts/N) 经 status_board_tty 参数传给 fsm_node, 状态板直写
    # 该终端; board_tty:=/dev/pts/N 可手动指定, board_tty:=none 强制关闭
    # (状态板保持禁用, 全部打印回退普通日志).
    board_tty = LaunchConfiguration('board_tty').perform(context)
    if board_tty.lower() == 'none':
        board_tty = ''
    elif not board_tty:
        for fd in (1, 2):
            try:
                board_tty = os.ttyname(fd)
                break
            except OSError:
                continue

    super_params = {'config_name': super_config_name}
    if board_tty:
        super_params['status_board_tty'] = board_tty

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', default_rviz_config_path],
        output='screen'
    )

    perfect_drone_sim = Node(
        package='perfect_drone_sim',
        executable='perfect_drone_node',
        output='log',
        parameters=[{
            'config_name': perfect_drone_sim_config_name,
        }]
    )

    SUPER = Node(
        package='super_planner',
        executable='fsm_node',
        output='screen',
        parameters=[super_params],
    )

    return [rviz_node, perfect_drone_sim, SUPER]


def generate_launch_description():
    default_config_path = 'waypoint.yaml'
    default_data_path = 'benchmark.txt'

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_name', default_value=default_config_path,
        description='Yaml config file path'
    )
    declare_data_path_cmd = DeclareLaunchArgument(
        'data_name', default_value=default_data_path,
        description='Yaml config file path'
    )

    declare_board_tty_cmd = DeclareLaunchArgument(
        'board_tty', default_value='',
        description='状态板输出终端 (/dev/pts/N); 空=自动用 launch 自身终端, '
                    'none=关闭状态板'
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_data_path_cmd)
    ld.add_action(declare_board_tty_cmd)

    # SUPER 节点需要 launch 时刻才能确定状态板终端, 经 OpaqueFunction 构造
    ld.add_action(OpaqueFunction(function=launch_setup))

    return ld
