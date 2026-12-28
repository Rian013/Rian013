from setuptools import setup

setup(name='roverdeck', version='0.1.0', packages=['roverdeck'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/roverdeck']),
                  ('share/roverdeck', ['package.xml'])],
      entry_points={'console_scripts': ['mission=roverdeck.ros:main']})
