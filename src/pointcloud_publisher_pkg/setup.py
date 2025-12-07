import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'pointcloud_publisher_pkg' 

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (os.path.join('share', package_name, 'resource'), glob('resource/*')),
        
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='user@example.com',
    description='ROS 2 Point Cloud Publisher Package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pointcloud_publisher_node = pointcloud_publisher_pkg.publisher_node:main', 
        ],
    },
)