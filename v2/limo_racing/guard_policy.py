"""Pure fail-closed controller command timeout policy."""
import math


def command_allowed(enabled, heartbeat_age, command_age,
                    heartbeat_timeout=.50, command_timeout=.35):
    vals=[heartbeat_age,command_age,heartbeat_timeout,command_timeout]
    if not enabled or not all(math.isfinite(float(x)) for x in vals):
        return False
    return (0<=heartbeat_age<heartbeat_timeout and 0<=command_age<command_timeout)


def forward_ackermann(linear_x, angular_z, wheelbase, max_speed, max_steer):
    return ackermann_command(linear_x, angular_z, wheelbase, max_speed, max_steer)


def ackermann_command(linear_x, angular_z, wheelbase, max_speed, max_steer,
                      max_reverse_speed=0.):
    """Convert a signed bicycle Twist and independently cap both directions."""
    if not all(map(math.isfinite, (linear_x, angular_z, wheelbase, max_speed, max_steer,
                                   max_reverse_speed))):
        return 0., 0.
    speed_cap = max_speed if linear_x>=0. else max_reverse_speed
    if abs(linear_x) <= 1e-5 or min(wheelbase, speed_cap, max_steer) <= 0.:
        return 0., 0.
    # Compute steering from the original curvature before limiting the speed.
    steer = math.atan(wheelbase * angular_z / linear_x)
    speed = math.copysign(min(abs(linear_x),speed_cap),linear_x)
    return speed, max(-max_steer, min(max_steer, steer))
