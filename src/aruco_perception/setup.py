from setuptools import setup

setup(
    name='aruco_perception',
    version='0.2.0',
    packages=['aruco_perception'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/aruco_perception']),
        ('share/aruco_perception', ['package.xml']),
    ],
    entry_points={'console_scripts': ['aruco_node=aruco_perception.node:main', 'spot_node=aruco_perception.spot:main']},
)
