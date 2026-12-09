"""Static checks on ROS2 package consolidation and user entrypoints."""
from pathlib import Path
from limo_racing.localization import launch_cmd
from limo_racing.live_console import launch_args


ROOT = Path(__file__).resolve().parents[1]


def test_new_localization_entrypoint_starts_this_package():
    args = launch_cmd('/test/map.yaml', rviz=True, static_world=False)
    assert args == [
        'ros2', 'launch', 'limo_racing', 'localization.launch.py',
        'map:=/test/map.yaml', 'rviz:=true', 'static_world:=false',
    ]


def test_console_uses_unified_race_launch():
    args = launch_args('race', '/test/map.yaml', .34, .43)
    assert args[:4] == ['ros2', 'launch', 'limo_racing', 'live_race.launch.py']
    assert 'auto_start:=false' in args


def test_every_node_from_unified_package():
    launch_text = (ROOT / 'launch' / 'live_race.launch.py').read_text()
    assert launch_text.count("Node(package='limo_racing'") == 5
    assert "package='limo_live_race'" not in launch_text


def test_just_one_ros_package_manifest():
    assert len(list(ROOT.rglob('package.xml'))) == 1
    assert not (ROOT / 'limo_live_race').exists()
    assert not (ROOT / 'limo_racing_split').exists()


def test_default_localization_opens_rviz():
    args = launch_cmd()
    assert 'rviz:=true' in args
    assert 'map:=/home/lcb/LIMO_GAZEBO/ws_limo_humble/maps/completemap.yaml' in args

def test_map_config_is_in_setup_and_uses_latched_map():
    from pathlib import Path
    package = Path(__file__).resolve().parent.parent
    conf = (package / 'rviz' / 'localization.rviz').read_text()
    setup = (package / 'setup.py').read_text()
    assert 'rviz/*.rviz' in setup
    assert 'Value: /map' in conf
    assert 'Durability Policy: Transient Local' in conf
    assert 'Fixed Frame: map' in conf
