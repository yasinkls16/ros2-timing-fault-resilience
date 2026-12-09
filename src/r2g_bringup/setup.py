from glob import glob

from setuptools import find_packages, setup

package_name = 'r2g_bringup'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grup G02',
    maintainer_email='noreply@example.com',
    description='Launch dosyalari, parametreler ve RViz ayarlari',
    license='MIT',
    entry_points={
        'console_scripts': [

        ],
    },
)
