from setuptools import find_packages, setup

package_name = 'drd_target'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/trajectories.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='t462',
    maintainer_email='zacky.asyari1986@gmail.com',
    description='Scripted hostile target drone: Gazebo model, ground truth, RViz markers.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'target = drd_target.target_node:main',
        ],
    },
)
