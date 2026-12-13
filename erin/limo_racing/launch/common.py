"""Shared paths/defaults for limo_racing launch files."""
import os

# workspace (Docker container path). Override with ws:=... if yours differs.
WS = os.environ.get('LIMO_WS', '/home/erin/ws_limo_humble_ackermann')
MAPS = os.path.join(WS, 'maps')
MAP_YAML = os.path.join(MAPS, 'exam_map.yaml')
RACELINE = os.path.join(MAPS, 'exam_raceline.csv')
ADAPTER = os.path.join(WS, 'src', 'limo_ros2', 'limo_car', 'scripts', 'ackermann_twist_adapter.py')
