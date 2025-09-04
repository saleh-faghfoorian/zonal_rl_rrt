from setuptools import setup
import os
from glob import glob

package_name = 'zonal_rl_rrt'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), ['package.xml']),
        # install your data/ directory into the share tree
        (os.path.join('share', package_name, 'data'), glob('data/*.npy')),
        (os.path.join('share', package_name, 'utils'), glob('utils/*.py')),
        (os.path.join('share', package_name, 'output'), glob('output/*.py')),
        # (optional) install default param YAMLs if you have them
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # (optional) launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your@email.com',
    description='Zonal RL RRT package with ROS 2 integration',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'main_node = zonal_rl_rrt.nodes.main_node:main',
            'value_iteration_node = zonal_rl_rrt.nodes.value_iteration_node:main',
            'subgoal_generator_node = zonal_rl_rrt.nodes.subgoal_generator_node:main',
            'motion_planner_node = zonal_rl_rrt.nodes.motion_planner_node:main',
            '3D_motion_planning_node = zonal_rl_rrt.nodes.3D_motion_planning_node:main',
            'zone_partitioning_node = zonal_rl_rrt.nodes.zone_partitioning_node:main',
            'panda_quick_demo = zonal_rl_rrt.nodes.panda_quick_demo:main',
        ],
    },
)
