from setuptools import setup

setup(
    name='target_map',
    version='0.1.0',
    packages=['target_map'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/target_map']),
        ('share/target_map', ['package.xml']),
    ],
)
