from glob import glob
from setuptools import find_packages, setup

package_name = 'turtlesim_modes'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='William David Olaya Rojas y Paula Michel Rodriguez',
    maintainer_email='william.olaya-r@mail.escuelaig.edu.co',
    description='Controlador de tres modos para turtlesim.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'controller = turtlesim_modes.controller:main',
        ],
    },
)

