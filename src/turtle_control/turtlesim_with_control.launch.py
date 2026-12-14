"""Keep the original tutorial path working; use the package launch file."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    """Include the canonical launch file from the source package."""
    launch_file = (Path(__file__).parent / 'turtle_control' / 'turtle_control'
                   / 'launch' / Path(__file__).name)
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file)))
    ])
