from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'mmbot_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khushi Yadav',
    maintainer_email='khushiyadav2522@gmail.com',
    description=(
        'Object detection, pick-and-place, and mission state machine nodes '
        'for mmbot.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'object_detector = mmbot_mission.object_detector:main',
            'pick_place = mmbot_mission.pick_place:main',
            'mission_manager = mmbot_mission.mission_manager:main',
        ],
    },
)
