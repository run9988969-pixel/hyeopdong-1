from setuptools import find_packages, setup

package_name = 'client_web'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={'client_web': ['web_static/*', 'web_static/vendor/*', 'web_static/robot/*']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='hyeopdong-1',
    maintainer_email='user@todo.todo',
    description='Least-privilege client web ordering and spectator server for hyeopdong-1',
    license='MIT',
    entry_points={
        'console_scripts': [
            'client_web_node = client_web.web_server:main',
        ],
    },
)
