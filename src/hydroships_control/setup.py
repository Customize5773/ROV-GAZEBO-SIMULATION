import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'hydroships_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='HYDROships PPNS',
    maintainer_email='raisyapratama218006@gmail.com',
    description='Kendali & alokasi thruster ROV HYDROships (KKI 2026).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'thruster_allocator = hydroships_control.thruster_allocator:main',
            'teleop_keyboard = hydroships_control.teleop_keyboard:main',
        ],
    },
)
