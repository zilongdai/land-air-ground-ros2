from setuptools import setup

name = 'land_air_ground'

setup(
    name=name,
    version='1.0.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md']),
        ('share/' + name + '/launch', ['launch/ground.launch.py']),
        ('share/' + name + '/rviz', ['rviz/g1.rviz', 'rviz/g2.rviz']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=False,
    maintainer='Ground planning project',
    maintainer_email='maintainer@example.invalid',
    description='Ackermann planning experiments and RViz reference replay',
    license='Proprietary',
    entry_points={'console_scripts': [
        'planner = land_air_ground.node:main',
        'benchmark = land_air_ground.benchmark:main',
    ]},
)
