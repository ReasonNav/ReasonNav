from setuptools import find_packages, setup

import os
from glob import glob

package_name = 'gennav_sim_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('launch/*launch.[pxy][yma]*')),
    ],
    install_requires=['setuptools', 'pynput', 'simulation_interface'],
    zip_safe=True,
    maintainer='Haozhe Chen',
    maintainer_email='haozhe3@illinois.edu',
    description='control package for mm robot in simulation',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            f'chassis_controller = {package_name}.agent.control.ranger_mini_controller:main',
            f'teleop_keyboard = {package_name}.agent.control.teleop.keyboard:main',
            f'teleop_joystick = {package_name}.agent.control.teleop.joystick:main',
            f'npc_chat = {package_name}.npc.npc_chat:main',
            f'task_manager = {package_name}.gennav_sim_control.task.task_manager:main',
            ],
    },
)
