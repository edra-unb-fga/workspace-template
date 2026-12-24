from setuptools import setup

setup(
    name='px4_flight_adapter',
    version='0.1.0',
    packages=['px4_flight_adapter'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/px4_flight_adapter']),
        ('share/px4_flight_adapter', ['package.xml']),
    ],
    entry_points={
        'console_scripts': [
            'flight_adapter=px4_flight_adapter.adapter:main',
            'flight_node=px4_flight_adapter.flight_node:main',
        ]
    },
)
