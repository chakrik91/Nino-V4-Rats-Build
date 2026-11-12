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
        (share('config'), glob('config/*.yaml')),
        (share('config', 'actions', 'knee_forward'), glob('config/actions/knee_forward/*.txt')),
        (share('config', 'actions', 'knee_backward'), glob('config/actions/knee_backward/*.txt')),
        (share('config', 'actions'), glob('config/actions/*.yaml')),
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
            'walk_recorder = nino.walk_recorder:main',
            'teleop_keys = nino.teleop_keys:main',
            'export_actions = nino.export_actions:main',
            'action_player = nino.action_player:main',
            'show_pose = nino.show_pose:main',
            'play_frames = nino.play_frames:main',
        ],
    },
)
