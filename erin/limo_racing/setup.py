from glob import glob
from setuptools import setup

package_name = 'limo_racing'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='erin',
    maintainer_email='hwangseoyeong150@gmail.com',
    description='LIMO racing stack',
    license='MIT',
    entry_points={
        'console_scripts': [
            'global_path_publisher = limo_racing.global_path_publisher:main',
            'racer = limo_racing.racer:main',
            'make_raceline = limo_racing.make_raceline:main',
            'save_map = limo_racing.save_map:main',
            'go = limo_racing.go:main',
        ],
    },
)
