from glob import glob

from setuptools import find_packages, setup

package_name = 'r2g_sim'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/worlds', glob('worlds/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grup G02',
    maintainer_email='noreply@example.com',
    description='Hafif 2B robot simulatoru (diferansiyel surus, lidar, odometri)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim = r2g_sim.sim_node:main',
        ],
    },
)
