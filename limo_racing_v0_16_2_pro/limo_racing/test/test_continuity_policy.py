"""v0.13: planner lag cannot alone trigger motion or an unnecessary stop."""
import numpy as np
from limo_racing.continuity_policy import (
    route_priority, reanchor_recent_route, select_validated_route, recent_transform_ok,
    display_local_path,
)
from limo_racing.speed_policy import fastest_safe_command


def straight(y=0.):
    return np.column_stack((np.linspace(0.,3.,61), np.full(61,y)))


def test_global_mode_never_selects_local_during_normal_drive():
    assert route_priority('global','LOCAL',True,False,True)==('GLOBAL',)
    assert route_priority('global','GLOBAL',False,False,True)==('GLOBAL',)


def test_global_recovery_can_use_local_only_until_rejoin():
    assert route_priority('global','LOCAL',True,True,True)==(
        'LOCAL','LOCAL_GRACE','GLOBAL')
    assert route_priority('global','GLOBAL',True,True,True)==('GLOBAL',)


def test_race_prioritizes_new_detour_then_cached_and_verified_global():
    assert route_priority('race','LOCAL',True,False,True)==(
        'LOCAL','LOCAL_GRACE','GLOBAL')
    assert route_priority('race','LOCAL',False,False,True)==(
        'LOCAL_GRACE','GLOBAL')
    assert route_priority('race','LOCAL',False,False,False)==('GLOBAL',)


def test_old_route_reanchored_only_when_close():
    route=straight()
    anchored=reanchor_recent_route(route,(.41,.04))
    assert anchored is not None
    assert np.allclose(anchored[0],(.41,.04))
    assert anchored[-1,0]==route[-1,0]
    assert reanchor_recent_route(route,(.41,1.0)) is None
    assert reanchor_recent_route(route,(3.5,0)) is None
    assert np.isclose(route[0,0],0.)  # stored path never changed


def test_select_fresh_validated_global_after_local_is_unsafe():
    local=straight(.35)
    global_path=straight(0.)
    def checker(path, cap):
        if np.max(path[:,1])>.1: return None
        return fastest_safe_command(path,(0.,0.,0.),cap,0.,0.,lambda x,y:True)
    result=select_validated_route((('LOCAL',local,1.),('GLOBAL',global_path,1.)),checker)
    assert result is not None and result[0]=='GLOBAL'
    assert result[3][0]==1.0


def test_cache_does_not_bypass_new_obstacle():
    route=straight(0.)
    # Vehicle can no longer proceed 0.5m along the previously good path.
    def checker(path,cap):
        return fastest_safe_command(path,(0.,0.,0.),cap,0.,0.,lambda x,y:x<.05)
    assert select_validated_route((('LOCAL_GRACE',route,.35),('GLOBAL',route,1.)),checker) is None


def test_invalid_paths_and_caps_are_skipped_not_assumed_safe():
    result=select_validated_route((
        ('bad_path',np.array([[float('nan'),0.],[1.,0.]]),1.),
        ('bad_cap',straight(),float('nan')),
        ('good',straight(),1.)),
        lambda path,cap:(cap,0.))
    assert result[0]=='good'


def test_invalid_strategy_fails_closed():
    try:route_priority('unknown','LOCAL',True)
    except ValueError:pass
    else:assert False


def test_tf_short_gap_but_not_real_loss():
    assert recent_transform_ok(0.10)
    assert not recent_transform_ok(.30)
    assert not recent_transform_ok(float('nan'))
    assert not recent_transform_ok(-.1)


def test_local_path_display_matches_active_driving_strategy():
    assert not display_local_path('global',False)
    assert display_local_path('global',True)
    assert display_local_path('race',False)
    assert not display_local_path('invalid',True)
