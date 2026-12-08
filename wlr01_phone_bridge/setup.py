from glob import glob

from setuptools import find_packages, setup

package_name = 'wlr01_phone_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='WLR-01',
    maintainer_email='user@todo.todo',
    description='ROS 2 bridge to the WLR-01 iPhone app (Wi-Fi or USB).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'phone_bridge = wlr01_phone_bridge.node:main',
            'phone_demo = wlr01_phone_bridge.demo:main',
            'display_stream = wlr01_phone_bridge.display_stream:main',
        ],
    },
)
