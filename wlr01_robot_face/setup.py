from glob import glob

from setuptools import find_packages, setup

package_name = 'wlr01_robot_face'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='WLR-01',
    maintainer_email='user@todo.todo',
    description='A robot face on the iPhone screen that reacts to the phone IMU.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_face = wlr01_robot_face.node:main',
        ],
    },
)
