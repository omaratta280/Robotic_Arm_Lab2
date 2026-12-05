import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'arm_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Omar Mohamed Atta',
    maintainer_email='omar.atta@example.com',
    description='Trajectory publisher, control GUI and integrated demo launch for the course arm',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'trajectory_publisher = arm_controller.trajectory_publisher:main',
            'arm_gui = arm_controller.gui:main',
        ],
    },
)
