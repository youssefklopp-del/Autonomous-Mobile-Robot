from glob import glob
from setuptools import find_packages, setup

setup(name='amr_system', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/amr_system']),
                  ('share/amr_system', ['package.xml']),
                  ('share/amr_system/launch', glob('launch/*.launch.py')),
                  ('share/amr_system/config', glob('config/*.json'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='AMR Team', maintainer_email='team@example.com',
      description='Pi camera, hybrid task control, odometry and ESP link', license='MIT',
      entry_points={'console_scripts': [
          'control_node=amr_system.nodes:control_main',
          'driver_node=amr_system.nodes:driver_main',
          'camera_node=amr_system.camera_node:main']})
