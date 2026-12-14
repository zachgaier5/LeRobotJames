from glob import glob
from setuptools import find_packages, setup

package_name = 'ultrasonic_servo'
setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zach',
    maintainer_email='zach@example.com',
    description='Ultrasonic distance controls a continuous-rotation servo.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'sensors_to_servo_command = ultrasonic_servo.sensors_to_servo_command:main',
        'continuous_servo_executor = ultrasonic_servo.continuous_servo_executor:main',
    ]},
)
