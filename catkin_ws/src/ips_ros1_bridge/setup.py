# Used by catkin_python_setup() in CMakeLists.txt; do not run it by hand.
from catkin_pkg.python_setup import generate_distutils_setup
from setuptools import setup

setup(**generate_distutils_setup(
    packages=['ips_ros1_bridge'],
    package_dir={'': 'src'},
))
