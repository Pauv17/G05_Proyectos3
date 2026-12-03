import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'g05_prii3_aruco'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pauv17',
    maintainer_email='Pauv17',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'aruco_coordenadas = g05_prii3_aruco.aruco_coordenadas:main',
        'aruco_coordenadas_sim = g05_prii3_aruco.aruco_coordenadas_sim:main',
        ],
    },
)
