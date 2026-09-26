from setuptools import setup

setup(name='edra_camera', version='0.1.0', packages=['edra_camera'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/edra_camera']),
                  ('share/edra_camera', ['package.xml'])],
      entry_points={'console_scripts': ['camera_probe=edra_camera.probe:main']})
