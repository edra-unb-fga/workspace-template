from setuptools import setup

setup(name='yolo_perception', version='0.2.0', packages=['yolo_perception'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/yolo_perception']),
                  ('share/yolo_perception', ['package.xml'])],
      entry_points={'console_scripts': ['yolo_node=yolo_perception.node:main']})
