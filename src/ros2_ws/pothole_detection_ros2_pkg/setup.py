from setuptools import setup

package_name = 'pothole_detection_ros2_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/msg', ['msg/potholebbox.msg']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetsonlab',
    maintainer_email='adekoyaomotoye@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tracking_node = pothole_detection_ros2_pkg.pothole_tracker_zed:main',
        ],
    },
)
