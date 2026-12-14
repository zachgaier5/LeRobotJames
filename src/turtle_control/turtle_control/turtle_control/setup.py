from glob import glob
from setuptools import find_packages, setup

package_name = 'turtle_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pgadamczyk',
    maintainer_email='pgadamczyk@todo.todo',
    description='Turtlesim tutorials with constant and varying velocity commands.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
	'turtle_commander_constant = turtle_control.turtle_commander_constant:main',
	'turtle_commander_varying = turtle_control.turtle_commander_varying:main'
        ],
    },
)
