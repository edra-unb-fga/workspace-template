from setuptools import setup

setup(
    name='pad_perception',
    version='0.2.0',
    packages=['pad_perception'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/pad_perception']),
        ('share/pad_perception', ['package.xml']),
    ],
    entry_points={'console_scripts': ['box_node=pad_perception.box_node:main', 'pad_node=pad_perception.node:main']},
)
