from glob import glob

from setuptools import find_packages, setup

package_name = "fsd_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="team",
    maintainer_email="navalag123@gmail.com",
    description="On-car deployment bring-up: localization + perception + planning + control.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "sim_signals = fsd_bringup.sim_signals:main",
        "viz_node = fsd_bringup.viz_node:main",
        "control_metrics = fsd_bringup.control_metrics:main",
        "control_panel = fsd_bringup.control_panel:main",
        "control_gui = fsd_bringup.control_gui:main",
        "sim_launcher = fsd_bringup.sim_launcher:main",
    ]},
)
