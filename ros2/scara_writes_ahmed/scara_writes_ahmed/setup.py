from setuptools import find_packages, setup
import os, glob
setup(name='scara_writes_ahmed', version='0.1.0', packages=find_packages(),
    data_files=[('share/ament_index/resource_index/packages', ['resource/scara_writes_ahmed']),
        ('share/scara_writes_ahmed', ['package.xml']),
        ('share/scara_writes_ahmed/launch', glob.glob('launch/*.py')),
        ('share/scara_writes_ahmed/urdf', glob.glob('urdf/*')),
        ('share/scara_writes_ahmed/worlds', glob.glob('worlds/*')),
        ('share/scara_writes_ahmed/meshes', glob.glob('meshes/*')),
        ('share/scara_writes_ahmed/data', glob.glob('data/*')),
        ('share/scara_writes_ahmed/config', glob.glob('config/*'))],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': ['writer_node = scara_writes_ahmed.writer_node:main']})
