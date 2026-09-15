"""On-car sensor drivers.

DONE:
  - SBG Ellipse-N  -> /imu/data, and GPS on /imu/nav_sat_fix remapped to
                      /gps/fix (see sbg.launch.py). Enable GNSS logging in the
                      SBG yaml once the antenna is fitted.

Handled elsewhere:
  - Camera          -> camera_node (Intel RealSense) is launched from
                      fsd_bringup/deploy.launch.py, publishing /camera/color_image,
                      /camera/depth_image, /camera/color_info. Set the mount
                      (camera_x_offset / camera_z_offset / camera_pitch) there.
  - Wheel speed     -> /vehicle/speed from the VCU over CAN (fsd_control/can_adapter).

TO BE DONE (only if the SBG GNSS is not used):
  - A standalone GPS / RTK driver publishing /gps/fix.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    drivers = get_package_share_directory("fsd_drivers")

    sbg = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(drivers, "launch", "sbg.launch.py")))

    return LaunchDescription([
        sbg,
        # camera_driver,   # TODO
        # gps_driver,      # TODO
    ])
