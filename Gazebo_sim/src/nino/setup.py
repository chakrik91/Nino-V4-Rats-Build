from glob import glob
from os.path import join

from setuptools import find_packages, setup

package_name = 'nino'


def share(*sub):
    return join('share', package_name, *sub)


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        (share(), ['package.xml']),
        (share('config'), glob('config/*')),
        (share('launch'), glob('launch/*.launch.py')),
        (share('meshes', 'visual'), glob('meshes/visual/*.stl')),
        (share('meshes', 'collision'), glob('meshes/collision/*.stl')),
        (share('rviz'), glob('rviz/*.rviz')),
        (share('urdf'), glob('urdf/*')),
        (share('worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='velmugilan',
    maintainer_email='velmugilansenthilkumar@gmail.com',
    description='Description and Gazebo simulation of the Nino V3 humanoid.',
    license='Proprietary',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'walker = nino.walker:main',
        ],
    },
)
