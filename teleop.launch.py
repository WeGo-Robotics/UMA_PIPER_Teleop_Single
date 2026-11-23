"""Piper UMA teleop, one arm: the AgileX driver (agx_arm_ctrl_single) and the UMA handle bridge (uma_ros_node).

Taken from WeGo-Robotics/UMA_PIPER_Teleop (d4d65bf) spot_teleop/spot_teleop.launch.py, made one arm with the SPOT-only
parts removed. Every name ends in `single` (CAN single_arm / single_uma, /feedback/joint_states_single, ...); `hand`
only says which UMA handle it is (left / right: its key layout and joint directions).

- driver: /control/move_js -> /gate/move_js_single, /control/joint_states -> /gate/joint_states_single (teleop_gate.py's
  outputs: nothing reaches the arm without the gate), the other driver topics suffixed _single, PYTHONPATH starts with
  the verified pyAgxArm (PYAGXARM_ROOT, default third_party/pyAgxArm)
- bridge: UMA_Control's uma_bringup bridge (C++), its names set to the single ones (node /uma_single)
- vr_teleop is NOT started here: started inside ros2 launch it handled its inputs ~1 s late on our PC (refusing "no fresh
  handle pose"), the same node started on its own did not. run_teleop.sh starts it next to this launch.

    ros2 launch teleop.launch.py hand:=left
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
PYAGXARM_ROOT = os.path.expanduser(os.environ.get('PYAGXARM_ROOT', os.path.join(HERE, 'third_party', 'pyAgxArm')))
DRIVER_TOPICS = ('/feedback/joint_states', '/feedback/tcp_pose', '/feedback/arm_status', '/feedback/arm_ctrl_states',
                 '/feedback/gripper_status', '/feedback/hand_status', '/feedback/leader_joint_angles',
                 '/control/move_j', '/control/move_p', '/control/move_l', '/control/move_c', '/control/move_mit',
                 '/control/gripper', '/control/hand', '/control/hand_position_time',
                 '/enable_agx_arm', '/move_home', '/exit_teach_mode')
# the bridge's names (UMA_Control bridge_launch derives them from the side; here they are the single ones)
BRIDGE_NAMES = {
    'node_name': 'uma_single',
    'uma_pose_topic': '/single_handle_pose',
    'remote_joint_topic_in': '/control/joint_states_single_raw',
    'remote_joint_topic_out': '/control/move_js_single',
    'remote_joint_single_topic': '/feedback/joint_states_single',
    'teleop_enable_topic': '/single_teleop_enable',
    'remote_service_name': 'single_teleop_trigger',
    'nero_gripper_topic_name': '/control/joint_states_single',
}


def build(context):
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    hand = get('hand')
    if hand not in ('left', 'right'):
        raise ValueError(f'hand: left or right (which UMA handle), got {hand}')
    remaps = [(t, f'{t}_single') for t in DRIVER_TOPICS]
    remaps += [('/control/move_js', '/gate/move_js_single'), ('/control/joint_states', '/gate/joint_states_single')]
    driver = Node(
        package='agx_arm_ctrl', executable='agx_arm_ctrl_single', name='agx_arm_ctrl_single', prefix='/usr/bin/python3',
        output='screen', ros_arguments=['--log-level', get('log_level')],
        parameters=[{'can_port': get('arm_can'), 'arm_type': 'piper',
                     'effector_type': 'agx_gripper', 'auto_enable': True, 'speed_percent': int(get('speed_percent')),
                     'pub_rate': 200.0, 'enable_timeout': 5.0, 'installation_pos': 'horizontal',
                     'firmware_version': get('firmware_version'), 'payload': 'empty', 'tcp_offset': [0.0] * 6,
                     'publish_gripper_joint': True}],
        remappings=remaps,
        additional_env={'PYTHONPATH': PYAGXARM_ROOT + os.pathsep + os.environ.get('PYTHONPATH', ''),
                        'PYTHONNOUSERSITE': ''})           # empty: ~/.local back on (python-can)

    # the bridge: UMA_Control's builder for this hand (handle geometry, profile home, gripper), names swapped
    import uma_bringup.bridge_launch as bl
    side_values = bl._side_values

    def single(side, arm_type):
        values = side_values(side, arm_type)
        values.update(BRIDGE_NAMES)
        return values
    bl._side_values = single
    try:
        bridge = bl._cpp_bridge(context, hand, 'piper', {
            'profile_path': LaunchConfiguration('profile'), 'port_name': get('uma_can'), 'pub_rate': '200.0',
            'log_level': get('log_level'), 'gripper_width_min': '0.00', 'gripper_width_max': get('gripper_width_max')})
    finally:
        bl._side_values = side_values
    return [driver, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hand', default_value='left', description='Which UMA handle: left or right.'),
        DeclareLaunchArgument('profile', default_value=os.path.join(
            HERE, 'src/UMA_Control/uma_bringup/config/piper_profile.yaml'),
            description='UMA_Control robot profile (URDF, frames, workspace) for the bridge.'),
        DeclareLaunchArgument('firmware_version', default_value='v188', description='pyAgxArm firmware profile.'),
        DeclareLaunchArgument('speed_percent', default_value='100',
                              description='Driver speed percent (AgileX default); the gate limits joints to 1 rad/s.'),
        DeclareLaunchArgument('gripper_width_max', default_value='0.07',
                              description='UMA trigger full open (m): 0.07 for the AgileX standard gripper.'),
        DeclareLaunchArgument('arm_can', default_value='single_arm'),
        DeclareLaunchArgument('uma_can', default_value='single_uma'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=build),
    ])
