from glob import glob

from setuptools import find_packages, setup

package_name = 'rov_motor_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Thamil Selvan',
    maintainer_email='tamilselvan1709@gmail.com',
    description='cmd_vel to thruster RPM bridge with simulated motor response',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_sim_node = rov_motor_sim.motor_sim_node:main',
            'cmd_vel_demo = rov_motor_sim.cmd_vel_demo:main',
        ],
    },
)
