"""ROS-free progressive detour policy.

Normal driving: prefer short, trackable routes. After a blocked attempt,
prioritize increased clearance and route novelty, but NEVER override collision
checks or assume previously visited blind spots remain unobstructed.
"""


def recovery_level(attempts, seconds_in_replan=0.0):
    """0 normal, 1 moderately conservative, 2 safer, 3 most clearance-biased."""
    return min(3, max(0, int(attempts)) + max(0, int(seconds_in_replan // 6.0)))


def route_score(length, clearance_low, clearance_mean, novelty, level):
    level = max(0, min(3, int(level)))
    weights = ((0.9, 1.0, .25, .0),
               (0.60, 2.0, .45, .6),
               (0.35, 4.0, .8, 1.0),
               (0.20, 6.0, 1.1, 1.5))
    distance_weight, low_weight, mean_weight, novelty_weight = weights[level]
    return (-distance_weight*float(length) + low_weight*float(clearance_low)
            + mean_weight*float(clearance_mean) + novelty_weight*min(1., float(novelty)))


def clearance_weight(level):
    return (0.025, 0.06, 0.12, 0.20)[max(0, min(3, int(level)))]
