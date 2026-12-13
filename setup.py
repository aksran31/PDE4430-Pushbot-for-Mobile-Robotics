from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'bay_pusher'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'),
         glob('urdf/*')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*')),
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Akamksha',
    maintainer_email='akamksharanil@gmail.com',
    description='Autonomous mobile robot for PDE4430.',
    license='',
    entry_points={
        'console_scripts': [
            # step 3: the web cage sequencer node and the keyboard console
            'web_cage = bay_pusher.web_cage_node:main',
            'spidey_console = bay_pusher.spidey_console:main',
            # step 4: camera perception and the fetch autopilot
            'object_detector = bay_pusher.object_detector:main',
            'auto_pilot = bay_pusher.auto_pilot_node:main',
            'scan_filter = bay_pusher.scan_filter:main',
        ],
    },
)