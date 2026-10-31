from setuptools import find_packages, setup

package_name = 'ips_ros2_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ips_onboard maintainers',
    maintainer_email='hylee101001@gmail.com',
    description='Republishes every ws-ips Zenoh topic as native ROS 2 messages under /ips.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # `ros2 run ips_ros2_bridge bridge [args]`; `python3 -m ips_ros2_bridge` is the same
            'bridge = ips_ros2_bridge.__main__:main',
        ],
    },
)
