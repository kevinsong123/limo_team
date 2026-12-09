"""v0.12 route aggression and staged recovery regression tests."""
import math
import pytest
from limo_racing.aggression_policy import route_score, recovery_level, clearance_weight
from limo_racing.live_console import launch_args, ready_cmd

@pytest.mark.parametrize('attempts,seconds,want',[
    (0,0,0),(1,0,1),(1,5,1),(1,6.01,2),(1,12.01,3),
    (2,0,2),(3,0,3),(99,500,3)
])
def test_recovery_levels(attempts, seconds, want):
    assert recovery_level(attempts,seconds)==want

def test_first_level_prefers_shorter_path_even_if_less_clearance():
    aggressive=route_score(2.5,.20,.27,0.,0)
    conservative=route_score(4.5,.45,.55,0.,0)
    assert aggressive>conservative

def test_higher_levels_prioritize_clearance():
    short_close=route_score(2.5,.20,.27,.2,3)
    wide_detour=route_score(4.0,.46,.55,.6,3)
    assert wide_detour>short_close

def test_clearance_bias_increases_after_each_retry():
    weights=[clearance_weight(i) for i in range(4)]
    assert all(math.isfinite(x) and x>=0 for x in weights)
    assert weights==sorted(set(weights))

def test_global_prepares_full_armed_stack_without_starting():
    args=launch_args('global','/any/path.yaml',.34,.43)
    assert 'drive_strategy:=global' in args
    assert 'auto_start:=false' in args
    assert 'live_race.launch.py' in args
    assert 'max_speed:=1.0' in args

def test_race_prepares_full_armed_stack_without_starting():
    args=launch_args('race','/any/path.yaml',.34,.43)
    assert 'drive_strategy:=race' in args
    assert 'auto_start:=false' in args
    assert 'reverse_speed:=1.0' in args

