"""ROS-independent high-speed controller regression tests."""
import math
import numpy as np

from limo_racing.speed_policy import (accelerate_with_safety_cap,
                                         fastest_safe_command)
from limo_racing.safety import obstacle_speed_cap


def straight():
    return np.column_stack((np.linspace(0.,5.,101),np.zeros(101)))


def test_straight_unobstructed_cruises_at_one_meter_per_second():
    speed,steer=fastest_safe_command(
        straight(),(0.,0.,0.),1.,0.,0.,lambda x,y: True)
    assert speed==1.0 and abs(steer)<1e-10


def test_external_speed_cap_is_never_exceeded():
    command=fastest_safe_command(straight(),(0.,0.,0.),.45,0.,0.,lambda x,y: True)
    assert command is not None and command[0]<=.45


def test_rollout_rejects_unsafe_full_speed():
    command=fastest_safe_command(straight(),(0.,0.,0.),1.,0.,0.,lambda x,y:x<=.80)
    assert command is not None and command[0] < .70


def test_impossible_rollout_commands_no_motion():
    assert fastest_safe_command(
        straight(),(0.,0.,0.),1.,0.,0.,lambda x,y:False) is None


def test_braking_command_respects_cap_even_from_high_previous_speed():
    assert accelerate_with_safety_cap(.3,1.,.05,1.3,.3)==.3
    assert accelerate_with_safety_cap(1.,1.,.05,1.3,0.)==0.


def test_startup_acceleration_ramp_is_bounded():
    assert abs(accelerate_with_safety_cap(1.,0.,.05,1.3,1.)-.065)<1e-12
    assert accelerate_with_safety_cap(1.,.9,.1,1.3,1.)==1.


def test_lidar_braking_reduces_speed_as_scan_ages():
    near=obstacle_speed_cap(1.2,maximum_speed=1.,reaction_time=.3)
    old=obstacle_speed_cap(1.2,maximum_speed=1.,reaction_time=.6)
    assert 0.<old<near<=1.


def test_nonfinite_commands_fail_safe():
    assert accelerate_with_safety_cap(float('nan'),1.,.05,1.3,1.)==0.
    assert fastest_safe_command(straight(),(0.,0.,0.),float('nan'),0.,0.,
                                lambda x,y:True) is None


def test_tight_curve_reduces_speed_for_steering_and_yaw_limits():
    radius=.60
    t=np.linspace(0.,math.pi/2.,150)
    curved=np.column_stack((radius*np.sin(t),radius*(1.-np.cos(t))))
    steer=math.atan(.24/radius)
    cmd=fastest_safe_command(curved,(0.,0.,0.),1.,steer,steer,lambda x,y:True)
    assert cmd is not None
    assert cmd[0]<1.
    assert abs(cmd[0]*math.tan(cmd[1])/.24)<=1.55+1e-7


def test_any_selected_speed_never_exceeds_hard_one_mps_ceiling():
    command=fastest_safe_command(straight(),(0.,0.,0.),2.,0.,0.,lambda x,y:True)
    assert command is not None and command[0]==1.0
