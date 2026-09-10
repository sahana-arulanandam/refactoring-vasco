from glob import glob
from setuptools import find_packages, setup

package_name = 'vasco'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/configs', glob('configs/*.yaml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'scikit-image'],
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
            'roadgraph = vasco.roadgraph:main',
            'osm_context = vasco.osm_context:main',
            'road_centerline = vasco.road_centerline:main',
            'navigator = vasco.navigator:main',
            'path_builder = vasco.path_builder:main',
            'road_association = vasco.road_association:main',
            'goal_parser = vasco.goal_parser:main',
        ],
    },
)
