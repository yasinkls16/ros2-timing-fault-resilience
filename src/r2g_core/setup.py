from glob import glob

from setuptools import find_packages, setup

package_name = 'r2g_core'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grup G02',
    maintainer_email='noreply@example.com',
    description='Dagitik otonomi dugumleri: algilama, konum kestirimi, haritalama, planlama, kontrol, guard, izleme',
    license='MIT',
    entry_points={
        'console_scripts': [
            'perception = r2g_core.nodes.perception:main',
            'localization = r2g_core.nodes.localization:main',
            'mapping = r2g_core.nodes.mapping:main',
            'planner = r2g_core.nodes.planner:main',
            'controller = r2g_core.nodes.controller:main',
            'guard = r2g_core.nodes.guard:main',
            'mission = r2g_core.nodes.mission:main',
            'monitor = r2g_core.nodes.monitor:main',
            'all_in_one = r2g_core.nodes.all_in_one:main',
        ],
    },
)
