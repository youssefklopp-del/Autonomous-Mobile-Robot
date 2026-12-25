from glob import glob
from setuptools import find_packages,setup
setup(name='amr_vision',version='0.3.0',packages=find_packages(exclude=['test']),
      data_files=[('share/ament_index/resource_index/packages',['resource/amr_vision']),
                  ('share/amr_vision',['package.xml']),('share/amr_vision/config',glob('config/*.json')),
                  ('share/amr_vision/launch',glob('launch/*.launch.py'))],
      install_requires=['setuptools'],zip_safe=True,maintainer='AMR Vision Team',maintainer_email='team@example.com',
      description='Bench and ROS lane perception',license='MIT',
      entry_points={'console_scripts':['vision_node=amr_vision.ros_node:main','vision_workbench=amr_vision.cli:main']})
