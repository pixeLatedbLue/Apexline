import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'my_detection_package'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # install package.xml plus any trained weights (*.pt) so model_path can
        # resolve from the install share dir. Robust to weights being absent.
        ('share/' + package_name,
            ['package.xml'] + glob(package_name + '/*.pt')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='teamojasdv',
    maintainer_email='nitins.ojasracing@gmail.com',
    description='Camera cone detection (YOLO) publishing ConeArray for path planning.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = my_detection_package.camera_node:main',
            'yolo_node = my_detection_package.yolo_node:main',
            'cone_detection_node = my_detection_package.cone_detection_node:main',
            'slam_node = my_detection_package.slam_node:main',
            'slam_ekf = my_detection_package.slam_ekf:main',
            'display_node = my_detection_package.display_node:main',
            'validate_loop_closure = my_detection_package.validate_loop_closure:main',
            'validate_ekf = my_detection_package.validate_ekf:main',
        ],
    },
)
