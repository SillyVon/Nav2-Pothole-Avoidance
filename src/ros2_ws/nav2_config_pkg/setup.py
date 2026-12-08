from setuptools import setup
import os
from glob import glob

package_name = 'nav2_config_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yazan Kayali',
    maintainer_email='PUT-YOUR-EMAIL-HERE',
    description='Nav2, SLAM and map configuration for the pothole avoidance thesis',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [],
    },
)