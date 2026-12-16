from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'mmbot_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'description'),
         glob('description/*.xacro')),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.yaml')),
        (os.path.join('share', package_name, 'config', 'rviz'),
         glob('config/rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khushi Yadav',
    maintainer_email='khushiyadav2522@gmail.com',
    description=(
        'URDF/Xacro robot description and RViz display launch for the '
        'mmbot mobile manipulator.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
