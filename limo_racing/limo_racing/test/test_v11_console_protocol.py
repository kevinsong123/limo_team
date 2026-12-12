"""v0.11 behavior tests (no ROS installation required)."""
import json
import numpy as np
import pytest

from limo_racing.plan_protocol import encode_plan,decode_plan
from limo_racing.live_console import launch_args,service_cmd,ready_cmd
from limo_racing.guard_policy import command_allowed
from limo_racing.handover import reanchor_route,local_plan_cap


def test_atomic_plan_round_trip():
    points=np.array([[1.,2.],[1.1,2.1],[1.2,2.25]])
    data=encode_plan('DETOUR',points,(123,456))
    mode,got,stamp,reason=decode_plan(data)
    assert mode=='DETOUR' and stamp==(123,456) and reason==''
    np.testing.assert_allclose(got,points)


def test_atomic_stop_reason():
    mode,points,stamp,reason=decode_plan(encode_plan('STOP',None,(1,2),'NO_DETOUR'))
    assert mode=='STOP' and len(points)==0 and reason=='NO_DETOUR'

@pytest.mark.parametrize('payload',[
    '{"version":99}',
    '{"version":1,"mode":"FLY","sec":0,"nanosec":0,"points":[]}',
    '{"version":1,"mode":"FOLLOW","sec":0,"nanosec":0,"points":[[0,0]]}',
    '{"version":1,"mode":"FOLLOW","sec":0,"nanosec":-1,"points":[[0,0],[1,1]]}',
    '{"version":1,"mode":"FOLLOW","sec":0,"nanosec":0,"points":[[0,0],[1,NaN]]}',
])
def test_atomic_invalid_fails_closed(payload):
    with pytest.raises((ValueError,TypeError)):
        decode_plan(payload)


def test_launch_global_has_controller_but_only_global_normal_tracking():
    argv=launch_args('global','/tmp/map.yaml',.34,.43)
    assert 'live_race.launch.py' in argv
    assert 'drive_strategy:=global' in argv
    assert 'auto_start:=false' in argv
    assert 'reverse_speed:=1.0' in argv


def test_launch_race_requires_g():
    argv=launch_args('race','/tmp/map.yaml',.34,.43)
    assert 'live_race.launch.py' in argv
    assert 'auto_start:=false' in argv
    assert 'drive_strategy:=race' in argv
    assert service_cmd(True)[-1]=='{data: true}'
    assert service_cmd(False)[-1]=='{data: false}'
    assert ready_cmd()[-1]=='std_srvs/srv/Trigger'


def test_guard_stops_without_fresh_heartbeat():
    assert command_allowed(True,.10,.10)
    assert not command_allowed(True,.51,.10)
    assert not command_allowed(True,.1,.40)
    assert not command_allowed(False,.0,.0)
    assert not command_allowed(True,float('nan'),.0)


def test_plan_handover_on_route_only():
    line=np.array([[0.,0.],[.2,0.],[.4,0.],[.6,0.],[.8,0.]])
    p=reanchor_route(line,(.41,.01))
    assert p is not None and p.shape[0]>=2
    np.testing.assert_allclose(p[0],[.41,.01])
    assert reanchor_route(line,(.41,.5)) is None
    assert reanchor_route(line,(.8,0.)) is None


def test_local_stale_crawl_only():
    assert local_plan_cap(1.0,.1)==1.0
    assert local_plan_cap(1.0,.7)==.35
    assert local_plan_cap(.2,.7)==.2
