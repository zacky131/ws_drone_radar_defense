from setuptools import find_packages, setup

package_name = 'drd_viz'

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
    description='RViz2 visualization for the drone radar defense demo.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'vehicle_viz = drd_viz.vehicle_viz:main',
            'site_viz = drd_viz.site_viz:main',
            'fusion_viz = drd_viz.fusion_viz:main',
        ],
    },
)
