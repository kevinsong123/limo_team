from glob import glob
from setuptools import setup

package_name = 'limo_racing'

setup(
    name=package_name,
    version='0.16.2',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='lcb',
    maintainer_email='lcb@example.com',
    description='LIMO AMCL localization and Ackermann racing for real hardware and Gazebo',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'localization = limo_racing.localization:main',
        'live_console = limo_racing.live_console:main',
        'real_race = limo_racing.live_console:real_main',
        'live_global = limo_racing.global_node:main',
        'live_local = limo_racing.local_node:main',
        'live_safety = limo_racing.safety_node:main',
        'live_controller = limo_racing.controller_node:main',
        'live_cmd_guard = limo_racing.cmd_guard:main',
    ]},
)
