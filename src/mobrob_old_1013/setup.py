from setuptools import find_packages, setup
import os
from glob import glob

package_name='mobrob'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include all launch files.
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        # Include all parameter (yaml) files - 'config' folder.
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml*'))),        
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='pi@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sensors_raw=mobrob.sensors_raw:main',
            'sensors_processor=mobrob.sensors_processor:main',
            'wheel_control=mobrob.wheel_control:main',
            'set_desired_wheel_speeds=mobrob.set_desired_wheel_speeds:main', 
            'mobile_robot_kinematic_simulator=mobrob.mobile_robot_kinematic_simulator:main', 
            'mobile_robot_animator=mobrob.mobile_robot_animator:main', 
	        'set_desired_wheel_speeds_by_path_specs=mobrob.set_desired_wheel_speeds_by_path_specs:main',
        ## Add an "entry point" to the file "dead_reckoning.py", function "main". It will be much like the others above. 
        ## Remember a comma after the previous one: we are continuing an existing list. 
        ## Then save this file, Removing "_HWK" removed from the name.
            'dead_reckoning=mobrob.dead_reckoning:main'
        ],
    },
)
