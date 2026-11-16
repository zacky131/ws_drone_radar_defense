from setuptools import find_packages, setup

package_name = 'drd_fusion'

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
    description='Master fusion for the drone radar defense demo: bearing triangulation, EKF with out-of-sequence replay, containment radii.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'master_fusion = drd_fusion.master_fusion:main',
        ],
    },
)
