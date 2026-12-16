from glob import glob
from setuptools import find_packages, setup

package_name = 'block_control'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='hyeopdong-1',
    maintainer_email='user@todo.todo',
    description='Block assembly FSM, SQLite WAL state store, 2.5D transport planner, and GatewaySkills',
    license='MIT',
    entry_points={
        'console_scripts': [
            'block_fsm = block_control.fsm_server:main',
            'skill_test = block_control.skill_test_cli:main',
            'station_tf_node = block_control.station_tf_node:main',
            'block_fsm_node = block_control.block_fsm_node:main',
            'cell_lifecycle_manager = block_control.cell_lifecycle_manager:main',
        ],
    },
)
