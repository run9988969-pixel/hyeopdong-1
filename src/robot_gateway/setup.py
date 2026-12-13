from setuptools import find_packages, setup

package_name = 'robot_gateway'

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
    description='Vendor-agnostic write gateway for robot control, E-STOP, recovery, and audit log',
    license='MIT',
)
