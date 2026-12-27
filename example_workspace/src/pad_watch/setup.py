from setuptools import setup

setup(
    name='pad_watch',
    version='0.1.0',
    packages=['pad_watch'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/pad_watch']),
        ('share/pad_watch', ['package.xml']),
    ],
    entry_points={'console_scripts': ['front_camera=pad_watch.front_camera:main']},
)
