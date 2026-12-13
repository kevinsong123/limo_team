"""Sim / real LIMO switch.

  Gazebo (laptop):   nothing to set (same behaviour as before)
  Real LIMO Pro:     export LIMO_REAL=1
                     export LIMO_WS=/home/agilex/Documents/erin_ws   (folder with maps/ and *.yaml)
"""
import os

SIM_WS = '/home/erin/ws_limo_humble_ackermann'
REAL = os.environ.get('LIMO_REAL', '0').strip().lower() in ('1', 'true', 'yes')


def workspace():
    ws = os.environ.get('LIMO_WS')
    if ws:
        return ws
    if not REAL and os.path.isdir(SIM_WS):
        return SIM_WS
    return os.getcwd()
