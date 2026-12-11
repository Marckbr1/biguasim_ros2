import os
from glob import glob
from setuptools import setup

package_name = 'biguasim_ekf_robot_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='EKF estandar de ROS 2 (robot_localization) configurado para BiguaSim, sin cambios',
    license='MIT',
    entry_points={'console_scripts': []},
)
