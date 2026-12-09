import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'autorace_basic'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*')))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kdya08',
    maintainer_email='kdya08@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'odom_test = autorace_basic.missions.odom_test:main',
            'hsv_trackbar = autorace_basic.missions.hsv_trackbar_ros:main',
            'line_tracing = autorace_basic.missions.line_tracing:main',
            'core = autorace_basic.core.core:main',
            'traffic_light = autorace_basic.missions.traffic_light:main',
            'intersection = autorace_basic.missions.intersection:main',
            'construction_sign = autorace_basic.missions.construction_sign:main',
            'construction = autorace_basic.missions.construction:main',
            'parking_sign = autorace_basic.missions.parking_sign:main',
            'parking = autorace_basic.missions.parking:main',
            'blockbar = autorace_basic.missions.blockbar:main',
            'tunnel_sign = autorace_basic.missions.tunnel_sign:main',
            'tunnel_nav2 = autorace_basic.missions.tunnel_nav2:main'
        ],
    },
)
