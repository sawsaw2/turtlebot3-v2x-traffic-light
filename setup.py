from glob import glob

from setuptools import setup

package_name = 'tb3_v2x'
setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ahmed',
    maintainer_email='ahmed@example.com',
    description='Task 4: V2X traffic light with 3 TurtleBot3',
    license='MIT',
    entry_points={'console_scripts': [
        'agent = tb3_v2x.agent:main',
        'traffic_light = tb3_v2x.traffic_light:main',
        'v2x_network = tb3_v2x.v2x_network:main',
        'metrics = tb3_v2x.metrics:main',
        'recorder = tb3_v2x.recorder:main',
    ]},
)
