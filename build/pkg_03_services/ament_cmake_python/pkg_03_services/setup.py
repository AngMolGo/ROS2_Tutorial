from setuptools import find_packages
from setuptools import setup

setup(
    name='pkg_03_services',
    version='0.0.0',
    packages=find_packages(
        include=('pkg_03_services', 'pkg_03_services.*')),
)
