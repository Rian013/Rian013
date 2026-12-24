from setuptools import setup
from glob import glob

setup(name='exitnav',version='1.0.0',packages=['exitnav'], tests_require=['pytest'],
      data_files=[('share/ament_index/resource_index/packages',['resource/exitnav']),
                  ('share/exitnav',['package.xml'])]+[
                      ('share/exitnav/'+d,glob(d+'/*.*')) for d in ['maps','launch','worlds']],
      entry_points={'console_scripts':['navigate = exitnav.node:main',
                                       'crossing = exitnav.node:crossing', 'escort = exitnav.node:escort']})
