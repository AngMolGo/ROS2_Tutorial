from setuptools import find_packages
from setuptools import setup

setup(
    name='pkg_04_msgs',
    version='0.0.0',
    packages=find_packages(
        include=('pkg_04_msgs', 'pkg_04_msgs.*')),
)
