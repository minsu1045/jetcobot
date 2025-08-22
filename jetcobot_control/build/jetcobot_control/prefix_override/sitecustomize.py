import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/jetcobot/ros2_ws/src/jetcobot_control/install/jetcobot_control'
