from glob import glob
from setuptools import find_packages, setup

package_name = 'osm_graph'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/osm_graph']),
        ('share/osm_graph', ['package.xml']),
        ('share/osm_graph/config', glob('config/*')),
        ('share/osm_graph/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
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
            'graph_builder = osm_graph.graph_builder:main',
            'graph_viewer = osm_graph.graph_viewer:main',
        ],
    },
)
