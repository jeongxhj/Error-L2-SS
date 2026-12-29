from setuptools import setup
import os
from glob import glob


package_name = 'state_machine'

#colcon build --symlink-install keeps links to deleted launch files in its build folder, skip those
launch_files = [f for f in glob(os.path.join('launch', '*launch.[pxy][yma]*')) if os.path.exists(f)]

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), launch_files),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ForzaETH',
    maintainer_email='nicolas.baumann@pbl.ee.ethz.ch',
    description='The state_machine package',
    license='MIT',
    entry_points={
        'console_scripts': [
            'state_machine = state_machine.state_machine:main', # runs main in state_machine.py
        ],
    },
)
