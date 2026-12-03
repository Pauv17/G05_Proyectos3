import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'g05_prii3_nav_jetbot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pauv17',
    maintainer_email='pauvaya17@gmail.com',
    description='G05 PRII3 Sprint 3: SLAM, navegacion y ArUcos con el Jetbot real (F1L3)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aruco_detector = g05_prii3_nav_jetbot.aruco_detector:main',
            'predefined_navigation = g05_prii3_nav_jetbot.predefined_navigation:main',
            'autonomous_navigation = g05_prii3_nav_jetbot.autonomous_navigation:main',
            'eurobot_navigation = g05_prii3_nav_jetbot.eurobot_navigation:main',
            'vision_navigation = g05_prii3_nav_jetbot.vision_navigation:main',
        ],
    },
)
