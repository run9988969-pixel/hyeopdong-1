from glob import glob
from setuptools import find_packages, setup

package_name = 'm0609_monitor'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['web_static/*', 'web_static/panels/*', 'web_static/panels/manual/*', 'web_static/vendor/*']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='M0609 + RG2 read-only monitoring UI',
    license='MIT',
    entry_points={'console_scripts': ['monitor = m0609_monitor.app:main']},
)
