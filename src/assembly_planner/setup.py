from setuptools import find_packages, setup

package_name = 'assembly_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='hyeopdong-1',
    maintainer_email='user@todo.todo',
    description='Rule-based LEGO block assembly validator, order planner, and grip/regrasp planner',
    license='MIT',
    entry_points={
        'console_scripts': [
            'assembly_planner = assembly_planner.server:main',
        ],
    },
)
