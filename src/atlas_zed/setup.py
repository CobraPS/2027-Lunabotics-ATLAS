"""Package setup for atlas_zed."""

from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'atlas_zed'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            os.path.join('share', package_name),
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jahmai Cabrera',
    maintainer_email='jahmaicabrera07@gmail.com',
    description=(
        'ATLAS launch and configuration package for the ZED 2i stereo camera.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'health_monitor = atlas_zed.health_monitor:main',
        ],
    },
)
