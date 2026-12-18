from glob import glob
import numpy
from setuptools import Extension, find_packages, setup

setup(name='la77_net_wrench', version='0.2.0', packages=find_packages(),
      ext_modules=[Extension('la77_net_wrench._native', ['native/compensation.cpp'],
                             include_dirs=[numpy.get_include()], language='c++',
                             extra_compile_args=['-O3', '-std=c++17', '-ffp-contract=off'])],
      data_files=[('share/ament_index/resource_index/packages', ['resource/la77_net_wrench']),
                  ('share/la77_net_wrench', ['package.xml']),
                  ('share/la77_net_wrench/config', glob('config/*')),
                  ('share/la77_net_wrench/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools', 'numpy'], zip_safe=False,
      maintainer='LA77 demo', maintainer_email='demo@example.invalid',
      description='Read-only dual-wrist static physical and configuration compensation',
      license='Proprietary', entry_points={'console_scripts': ['net_wrench_python = la77_net_wrench.node:main',
          'contact_detector = la77_net_wrench.contact_node:main',
          'wrench_client = la77_net_wrench.client:main']})
