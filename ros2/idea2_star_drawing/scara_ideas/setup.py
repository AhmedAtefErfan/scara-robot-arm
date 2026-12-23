from setuptools import setup
import os, glob
setup(name='scara_ideas',version='0.1.0',packages=['scara_ideas'],
 data_files=[('share/ament_index/resource_index/packages',['resource/scara_ideas']),
  ('share/scara_ideas',['package.xml']),
  ('share/scara_ideas/launch',glob.glob('launch/*.py')),
  ('share/scara_ideas/worlds',glob.glob('worlds/*.sdf')),
  ('share/scara_ideas/config',glob.glob('config/*.yaml')),
  ('share/scara_ideas/urdf',glob.glob('urdf/*.urdf')),
  ('share/scara_ideas/meshes',glob.glob('meshes/*.stl'))],
 entry_points={'console_scripts':['idea_node=scara_ideas.idea_node:main','recorder=scara_ideas.recorder:main']})
