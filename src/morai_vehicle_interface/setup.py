from setuptools import find_packages, setup

package_name = 'morai_vehicle_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='a',
    maintainer_email='a@todo.todo',
    description='MORAI UDP vehicle state to ROS 2 odometry and diagnostics',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vehicle_state_node = morai_vehicle_interface.vehicle_state_node:main',
            'vehicle_state_publisher = morai_vehicle_interface.vehicle_state_publisher:main',
            'vehicle_command_bridge = morai_vehicle_interface.vehicle_command_bridge:main',
            'vehicle_state_subscriber = morai_vehicle_interface.vehicle_state_subscriber:main',
            'gnss_localizer = morai_vehicle_interface.gnss_localizer:main',
        ],
    },
)
