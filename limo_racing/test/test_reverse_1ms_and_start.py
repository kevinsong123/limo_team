"""ROS-independent v0.9 reverse speed tests and launch interface checks."""
from pathlib import Path
import math
import numpy as np
from limo_racing.recovery import reverse_speed_command


def run(target=1., previous=0., measured=0., remaining=.5,
        steer=0., accel=1.3, brake=1.6, dt=.05):
    return reverse_speed_command(target,previous,measured,remaining,dt,accel,
                                 brake,.1,.035,1.55,steer,.24)


def test_reverse_speed_target_is_one_mps_not_old_point_one_four():
    assert run(target=1.,previous=1.,remaining=2.)==1.
    assert run(target=2.,previous=2.,remaining=2.)==1.
    assert run(target=.14,previous=1.,remaining=2.)==.14


def test_short_backtrack_requires_acceleration_and_braking():
    assert math.isclose(run(),.065)
    assert 0.<run(previous=1.,remaining=.10)<.5
    assert run(previous=1.,remaining=.035)==0.


def test_overspeed_from_odometry_results_in_brake_not_more_throttle():
    assert run(previous=1.,measured=-.9,remaining=.10)==0.


def test_reverse_steering_respects_yaw_rate():
    steer=.42
    v=run(previous=1.,remaining=2.,steer=steer)
    assert v*abs(math.tan(steer))/.24<=1.55+1e-9


def test_invalid_data_fails_closed():
    assert run(target=float('nan'))==0.
    assert run(remaining=float('inf'))==0.
    assert run(accel=-1.)==0.


def test_half_meter_brake_profile_does_not_overrun_in_ideal_model():
    """Kinematic idealization, NOT a Gazebo/hardware braking validation."""
    distance=0.;velocity=0.;previous=0.;top=0.
    for _ in range(120):
        cmd=run(previous=previous,measured=-velocity,
                remaining=max(0.,.5-distance))
        if cmd>=velocity:velocity=min(cmd,velocity+1.3*.05)
        else:velocity=max(cmd,velocity-1.6*.05)
        previous=cmd
        distance+=velocity*.05
        top=max(top,velocity)
        if distance>=.46 and velocity<.09:break
    assert .46<=distance<=.50
    assert .50<top<=1.0


def test_controller_launch_has_direct_start_options():
    root=Path(__file__).resolve().parents[1]
    controller=(root/'limo_racing/controller_node.py').read_text()
    launch=(root/'launch/live_controller.launch.py').read_text()
    assert "create_service(SetBool,'/live/race_enable'" in controller
    assert "self.declare_parameter('reverse_speed',1.0)" in controller
    assert 'keyboard_control' in controller and 'start_keyboard' in controller
    assert "DeclareLaunchArgument('auto_start',default_value='false')" in launch
    assert "DeclareLaunchArgument('reverse_speed',default_value='1.0')" in launch
    assert 'ParameterValue(LaunchConfiguration(\'auto_start\'),value_type=bool)' in launch
