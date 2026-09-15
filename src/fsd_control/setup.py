from glob import glob

from setuptools import find_packages, setup

package_name = "fsd_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="team",
    maintainer_email="navalag123@gmail.com",
    description="Low-level control: speed PID + steering to actuator commands, and the CAN bridge.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "control_node = fsd_control.control_node:main",
            "can_adapter = fsd_control.can_adapter:main",
            "wheel_odometry = fsd_control.wheel_odometry:main",
            "actuator_to_twist = fsd_control.actuator_to_twist:main",
            "mpc_control_node = fsd_control.mpc_control_node:main",
            "actuator_plant = fsd_control.actuator_plant:main",
            "validate_actuator = fsd_control.validate_actuator:main",
        ],
    },
)
