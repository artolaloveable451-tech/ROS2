from setuptools import find_packages, setup

package_name = 'warehouse_task_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='warehouse-robot-dev',
    maintainer_email='dev@example.com',
    description='高级任务调度（PDF §9）：接收 WMS 指令，编排 Nav2 导航与机械臂抓取，形成业务闭环',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 节点入口按里程碑补齐：
            #   M2 -> warehouse_imu     : imu_node = warehouse_imu.imu_node:main
            #   M5 -> warehouse_perception : object_perception_node = ...
            #   M8 -> warehouse_task_manager : task_manager_node = ...
        ],
    },
)
