from limo_racing.route_selector import RouteSelector


def test_global_by_default():
    s=RouteSelector()
    assert s.active=='GLOBAL'
    assert s.update('FOLLOW',0.1)=='GLOBAL'


def test_switch_to_local_on_blockage():
    s=RouteSelector()
    assert s.update('DETOUR',0.2)=='LOCAL'
    assert s.update('DETOUR_UNSMOOTHED',0.6)=='LOCAL'


def test_hysteresis_and_rejoin():
    s=RouteSelector(clear_frames=3,rejoin_distance=0.4)
    assert s.update('DETOUR',0.1)=='LOCAL'
    assert s.update('FOLLOW',0.45)=='LOCAL'
    assert s.update('FOLLOW',0.3)=='LOCAL'
    assert s.update('FOLLOW',0.3)=='LOCAL'
    assert s.update('DETOUR',0.2)=='LOCAL'
    assert s.update('FOLLOW',0.3)=='LOCAL'
    assert s.update('FOLLOW',0.3)=='LOCAL'
    assert s.update('FOLLOW',0.3)=='GLOBAL'


def test_bad_status_is_not_accepted():
    s=RouteSelector()
    try:
        s.update('STOP',0.1)
        assert False,'should reject STOP as active selection'
    except ValueError:
        pass
