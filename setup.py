from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'fossbot_control_interface'

setup(
    name=package_name,
    version='0.5.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='artur141006',
    maintainer_email='arturprywatowski@wp.pl',
    description='ROS 2 interface for controlling FOSSBot with clicks and gestures.',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'click_control_node = fossbot_control_interface.click_control_node:main',
            'dashboard_node = fossbot_control_interface.dashboard_node:main',
        ],
    },
)
