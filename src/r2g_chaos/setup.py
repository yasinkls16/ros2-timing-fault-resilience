from glob import glob

from setuptools import find_packages, setup

package_name = 'r2g_chaos'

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
    description='Hata enjeksiyonu: ag baglantisi emulatoru, CPU yuku, QoS kiyaslama',
    license='MIT',
    entry_points={
        'console_scripts': [
            'link_emulator = r2g_chaos.link_emulator:main',
            'cpu_stress = r2g_chaos.cpu_stress:main',
            'qos_bench = r2g_chaos.qos_bench:main',
        ],
    },
)
