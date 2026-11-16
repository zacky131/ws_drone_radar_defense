from setuptools import find_packages, setup

package_name = 'drd_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='t462',
    maintainer_email='zacky.asyari1986@gmail.com',
    description='Formation control for the drone radar defense demo: PX4 offboard station keeping around the target, gimbal ROI.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'formation_ctrl = drd_control.formation_ctrl:main',
        ],
    },
)
