from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/udev', glob('udev/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MOVIS',
    maintainer_email='movissocials@gmail.com',
    description='ESP32 bridges, command mux, hardware monitor and control GUI for the rover',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'drive_bridge = rover_control.drive_bridge:main',
            'mechanism_bridge = rover_control.mechanism_bridge:main',
            'cmd_vel_mux = rover_control.cmd_vel_mux:main',
            'hardware_monitor = rover_control.hardware_monitor:main',
            'rover_gui = rover_control.rover_gui:main',
        ],
    },
)
