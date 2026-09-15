from glob import glob

from setuptools import find_packages, setup

package_name = "fsd_localization"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="team",
    maintainer_email="navalag123@gmail.com",
    description="EKF sensor fusion (IMU + GPS + wheel speed) for global vehicle pose.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "localization_monitor = fsd_localization.localization_monitor:main",
        "odom_degrader = fsd_localization.odom_degrader:main",
    ]},
)
