"""Install the robot keyboard teleoperation package."""

from glob import glob

from setuptools import find_packages, setup

setup(
    name='teleop_key',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/teleop_key']),
        ('share/teleop_key', ['package.xml', 'README.md']),
        ('share/teleop_key/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='pi@todo.todo',
    description='Keyboard control with bounded, encoder-measured steps for mobrob.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['teleop_key = teleop_key.teleop_key:main']},
)
