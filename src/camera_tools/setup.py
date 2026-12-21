from setuptools import setup

setup(
    name='camera_tools',
    version='0.1.0',
    packages=['camera_tools'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/camera_tools']),
        ('share/camera_tools', ['package.xml']),
    ],
    entry_points={
        'console_scripts': ['camera_probe=camera_tools.probe:main', 'camera_frames=camera_tools.frames:main']
    },
)
