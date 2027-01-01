from glob import glob
from setuptools import setup

setup(name='br_bringup', version='0.1.0', packages=['br_bringup'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/br_bringup']),
                  ('share/br_bringup', ['package.xml']),
                  ('share/br_bringup/launch', glob('launch/*.launch.py'))],
      entry_points={'console_scripts': [
          'route_preview = br_bringup.route_preview:main',
          'calibrate = br_bringup.geometry:main',
          'selector = br_bringup.selector:main',
          'initialize = br_bringup.initialize:main']})
