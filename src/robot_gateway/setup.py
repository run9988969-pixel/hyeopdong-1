from setuptools import find_packages, setup

package_name = 'robot_gateway'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='hyeopdong-1',
    maintainer_email='user@todo.todo',
    description='Vendor-agnostic write gateway, PackML safety arbiter, lease manager, and HTTP client',
    license='MIT',
    entry_points={
        'console_scripts': [
            'arbiter = robot_gateway.arbiter_server:main',
            'arbiter_node = robot_gateway.arbiter_node:main',
        ],
    },
)
