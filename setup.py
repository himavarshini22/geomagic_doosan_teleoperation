from setuptools import setup
import os
from glob import glob

package_name = 'geomagic_doosan_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- ADD THESE LINES ---
        # 1. Copy launch files to share/package_name/launch
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        
        # 2. Copy config files to share/package_name/config
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # -----------------------
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your@email.com',
    description='Teleoperation bridge',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'teleop_node = geomagic_doosan_teleop.teleop_node:main',
            'speedl_node = geomagic_doosan_teleop.teleop_speedl:main',
            'haptic_teleop_node = geomagic_doosan_teleop.haptic_teleop:main',
            'sine_node = geomagic_doosan_teleop.sine:main',
        ],
    },
)