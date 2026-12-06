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
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='david',
    maintainer_email='david@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        "console_scripts": [
            "fire_simulator = firefighter_sim.fire_simulator:main",
            "firefighter_mission = firefighter_sim.firefighter_mission:main",
            'forest_markers = firefighter_sim.forest_markers:main',
            'fire_markers = firefighter_sim.fire_markers:main',
            'drone_markers = firefighter_sim.drone_markers:main',
        ],
    },
)