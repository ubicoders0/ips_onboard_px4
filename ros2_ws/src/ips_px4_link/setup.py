from setuptools import find_packages, setup

package_name = 'ips_px4_link'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/onboard.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ips_onboard maintainers',
    maintainer_email='hylee101001@gmail.com',
    description='Forwards the bridge cube pose (and velocity) to PX4 as VehicleOdometry on /fmu/in/vehicle_visual_odometry, '
                'and publishes PX4\'s fused pose back to the IPS server as a CubePoses cube over Zenoh.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # `ros2 run ips_px4_link ips_to_px4 [--ros-args -p cube_id:=<id>]`;
            # `python3 -m ips_px4_link` is the same
            'ips_to_px4 = ips_px4_link.__main__:main',
            # `ros2 run ips_px4_link px4_to_ips [--ros-args -p cube_id:=<id>]`
            'px4_to_ips = ips_px4_link.feedback_node:main',
        ],
    },
)
