from pathlib import Path
from setuptools import find_packages, setup
name = 'morai_navigation'
data = [('share/ament_index/resource_index/packages', ['resource/morai_navigation']), ('share/morai_navigation', ['package.xml'])]
for folder in ['maps', 'routes', 'rviz']:
    for path in Path(folder).rglob('*'):
        if path.is_file():
            data.append(('share/' + name + '/' + str(path.parent), [str(path)]))
setup(name=name, version='0.1.0', packages=find_packages(exclude=['test']),
      data_files=data, install_requires=['setuptools'], zip_safe=True,
      maintainer='a', maintainer_email='a@todo.todo',
      description='Migrated MORAI ROS 2 components', license='Proprietary',
      entry_points={'console_scripts': ['map_publisher = morai_navigation.map_publisher:main', 'global_planner = morai_navigation.global_planner:main', 'lattice_planner = morai_navigation.lattice_planner:main', 'lattice_inspector = morai_navigation.lattice_inspector:main', 'lattice_route_planner = morai_navigation.lattice_route_planner:main', 'execution_obstacle_bridge = morai_navigation.execution_obstacle_bridge:main', 'local_path_executor = morai_navigation.local_path_executor:main', 'path_tracker = morai_navigation.path_tracker:main', 'traffic_light_fsm = morai_navigation.traffic_light_fsm_node:main', 'route_rviz = morai_navigation.route_rviz:main']})
