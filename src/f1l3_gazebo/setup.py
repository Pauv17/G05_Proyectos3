from glob import glob
import os
from setuptools import setup

package_name = 'f1l3_gazebo'


setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ] + [
        # modelos de los ArUco (5x5) manteniendo la estructura de carpetas
        (os.path.join('share', package_name, os.path.dirname(f)), [f])
        for f in glob('models/**/*', recursive=True) if os.path.isfile(f)
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Custom F1L3 world for Gazebo simulation with TurtleBot3',
    license='Apache License 2.0',
    tests_require=['pytest'],
)
