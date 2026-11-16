import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'drd_web'


def tree(src):
    """data_files entries for every file under src, keeping the directory structure."""
    out = {}
    for path in glob(f'{src}/**/*', recursive=True):
        if os.path.isfile(path):
            out.setdefault(os.path.join('share', package_name, os.path.dirname(path)), []).append(path)
    return list(out.items())


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        *tree('static'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='t462',
    maintainer_email='zacky.asyari1986@gmail.com',
    description='Web console for the drone radar defense demo: scenarios, commands, 3D view.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'web = drd_web.server:main',
        ],
    },
)
