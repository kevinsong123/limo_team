"""Select Gazebo or LIMO hardware parameters for the race stack."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DriveProfile:
    max_speed: float
    wheelbase: float
    max_steer: float
    ackermann: bool
    enable_motion: bool
    limo_twist: bool = False


def drive_profile(real=False, enable_motion=False, max_speed=None, wheelbase=None, max_steer=None,
                  *, limo_twist=False):
    if enable_motion and not real:
        raise ValueError('--enable-motion requires real mode')
    if limo_twist and not real:
        raise ValueError('The LIMO Twist interface requires real mode')
    speed = max_speed if max_speed is not None else (.20 if real else 1.0)
    base = wheelbase if wheelbase is not None else (.20 if real else .24)
    steer = max_steer if max_steer is not None else .42
    if not math.isfinite(speed) or not .08 <= speed <= 1.0:
        raise ValueError('Expected max speed between 0.08 and 1.0 m/s')
    if not math.isfinite(base) or base <= 0.:
        raise ValueError('Wheelbase must be positive and finite')
    if not math.isfinite(steer) or not 0. < steer < math.pi/2:
        raise ValueError('Maximum steering angle must be between zero and pi/2')
    return DriveProfile(speed, base, steer, real, enable_motion, limo_twist)
