import os
from glob import glob
from setuptools import setup

package_name = 'biguasim_ekf_3d'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='EKF 3D: original sin cambios y ESKF adaptado (subacuatico y aereo)',
    license='MIT',
    entry_points={'console_scripts': ['ekf_3d_original = biguasim_ekf_3d.ekf_3d_original:main', 'ekf_3d_adaptado = biguasim_ekf_3d.ekf_3d_adaptado:main']},
)
