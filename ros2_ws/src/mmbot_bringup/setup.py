from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'mmbot_bringup'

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
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config', 'bridge'),
         glob('config/bridge/*.yaml')),
        (os.path.join('share', package_name, 'config', 'controllers'),
         glob('config/controllers/*.yaml')),
        (os.path.join('share', package_name, 'config', 'ekf'),
         glob('config/ekf/*.yaml')),
        (os.path.join('share', package_name, 'config', 'slam'),
         glob('config/slam/*.yaml')),
        (os.path.join('share', package_name, 'config', 'nav2'),
         glob('config/nav2/*.yaml')),
        (os.path.join('share', package_name, 'maps'),
         glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khushi Yadav',
    maintainer_email='khushiyadav2522@gmail.com',
    description=(
        'Gazebo simulation worlds, bridge, controllers, and launch files '
        'for mmbot.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
