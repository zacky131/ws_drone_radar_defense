from setuptools import find_packages, setup

package_name = 'drd_sensors'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/sensors.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='t462',
    maintainer_email='zacky.asyari1986@gmail.com',
    description='Sensor emulators for the drone radar defense demo: gimbal-camera bearings and ground radar, from Gazebo truth plus the error budget.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'bearing_sensor = drd_sensors.bearing_sensor:main',
            'radar_emulator = drd_sensors.radar_emulator:main',
            'truth_recorder = drd_sensors.truth_recorder:main',
        ],
    },
)
