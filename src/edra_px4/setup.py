from setuptools import setup

setup(name='edra_px4', version='0.1.0', packages=['edra_px4'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/edra_px4']),
                  ('share/edra_px4', ['package.xml'])],
      entry_points={'console_scripts': ['flight_adapter=edra_px4.adapter:main']})
