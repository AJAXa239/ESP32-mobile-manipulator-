
from setuptools import find_packages, setup

package_name = 'mobile_manipulator_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ajay',
    maintainer_email='ajay@example.com',
    description='MoveIt to ESP32 micro-ROS trajectory bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = mobile_manipulator_bridge.bridge_node:main',
        ],
    },
)

