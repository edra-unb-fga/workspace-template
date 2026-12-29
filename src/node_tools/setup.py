from setuptools import setup

setup(
    name='node_tools',
    version='0.1.0',
    packages=['node_tools'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/node_tools']),
        ('share/node_tools', ['package.xml']),
    ],
)
