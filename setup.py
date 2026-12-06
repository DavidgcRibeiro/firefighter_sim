import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'firefighter_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('firefighter_sim/worlds/*.sdf')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tomas',
    maintainer_email='tomas@example.com',
    description='Firefighter drone simulation',
    license='TODO',
    entry_points={
        'console_scripts': [
            'fire_markers = firefighter_sim.fire_markers:main',
            'fire_sensor = firefighter_sim.fire_sensor:main',
            'drone_markers = firefighter_sim.drone_markers:main',
            'forest_markers = firefighter_sim.forest_markers:main',
            'fire_simulator = firefighter_sim.fire_simulator:main',
            'firefighter_mission = firefighter_sim.firefighter_mission:main',
            'fake_drone = firefighter_sim.fake_drone:main',
            'fire_camera = firefighter_sim.fire_camera:main',
        ],
    },
)