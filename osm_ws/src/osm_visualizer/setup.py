from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'osm_visualizer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/osm_visualizer']),
    ('share/osm_visualizer', ['package.xml']),

    ('share/osm_visualizer/configs', glob('configs/*')),
    ('share/osm_visualizer/maps', glob('maps/*')),
    ('share/osm_visualizer/rviz2', glob('rviz2/*')),
    ],
    
    
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sahana',
    maintainer_email='arulsahana2005@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'minimal_osm_viz = osm_visualizer.minimal_osm_viz:main',
            'semantic_viz = osm_visualizer.semantic_viz:main',
        ],
    },
)
