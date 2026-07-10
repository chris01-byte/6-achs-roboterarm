from setuptools import setup
from glob import glob
import os
from pathlib import Path

package_name = 'roboterarm_ros2'
repo_root = Path(__file__).resolve().parents[3]
host_dir = repo_root / 'host'
host_modules = [
    'config.py',
    'modbus_comm.py',
    'motor.py',
    'collision.py',
    'trajectory.py',
    'kinematics.py',
    'robot_controller.py',
    'robot_config.yaml',
]

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # Der ROS-Node verwendet dieselbe getestete Host-Schicht wie die GUI.
        # Sie wird mitinstalliert, damit ros2 launch nicht von --symlink-install
        # oder der ursprünglichen Checkout-Struktur abhängt.
        (
            os.path.join('share', package_name, 'host'),
            [str(host_dir / filename) for filename in host_modules],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Roboterarm Team',
    maintainer_email='user@example.com',
    description='ROS2 Foxy Node für 6-Achs Roboterarm (ESS17-RS / Modbus RTU)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robot_node = roboterarm_ros2.robot_node:main',
            'joint_commander = roboterarm_ros2.joint_commander:main',
        ],
    },
)
