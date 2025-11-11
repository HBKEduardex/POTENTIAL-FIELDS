from setuptools import find_packages, setup

package_name = 'robot_motion_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eduardex',
    maintainer_email='HBKEduardex@users.noreply.github.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'control_robot = robot_motion_control.pub_cmd:main',
            'teleop_control = robot_motion_control.teleop_control:main',
            'read_lidar = robot_motion_control.read_lidar:main',
            'pub_lidar = robot_motion_control.pub_lidar:main',
            'pub_odom = robot_motion_control.pub_odom:main',      
            'sub_controller = robot_motion_control.sub_controller:main',

        ],
    },
)
