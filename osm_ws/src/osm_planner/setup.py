from glob import glob
from setuptools import find_packages, setup

package_name = 'osm_planner'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/osm_planner']),
        ('share/osm_planner', ['package.xml']),
        ('share/osm_planner/configs', glob('configs/*')),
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
            'planner = osm_planner.planner:main',
            'osm_local_planner = osm_planner.osm_local_planner:main',
        ],
    },
)
