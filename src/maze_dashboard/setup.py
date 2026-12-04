from glob import glob

from setuptools import setup

package_name = 'maze_dashboard'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='logan',
    description='Web dashboard for the Pinky maze',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dashboard = maze_dashboard.server:main',
        ],
    },
)
