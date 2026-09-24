from glob import glob

from setuptools import find_packages, setup

package_name = 'warehouse_imu'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='warehouse-robot-dev',
    maintainer_email='dev@example.com',
    description='Serial IMU ingest for the warehouse robot (PDF section 3).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_node = warehouse_imu.imu_node:main',
        ],
    },
)
