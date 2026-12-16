from pathlib import Path
from setuptools import find_packages, setup
name = 'morai_camera'
data = [('share/ament_index/resource_index/packages', ['resource/morai_camera']), ('share/morai_camera', ['package.xml'])]
for folder in ['config', 'launch']:
    for path in Path(folder).rglob('*'):
        if path.is_file():
            data.append(('share/' + name + '/' + str(path.parent), [str(path)]))
setup(name=name, version='0.1.0', packages=find_packages(exclude=['test']),
      data_files=data, install_requires=['setuptools'], zip_safe=True,
      maintainer='a', maintainer_email='a@todo.todo',
      description='Migrated MORAI ROS 2 components', license='Proprietary',
      entry_points={'console_scripts': ['camera_receiver = morai_camera.camera_receiver:main', 'lane_detector = morai_camera.lane_detector:main', 'parking_detector = morai_camera.parking_detector:main', 'parking_mission = morai_camera.parking_mission_node:main',
          'tunnel_controller = morai_camera.tunnel_trial:controller_main',
          'tunnel_actuator = morai_camera.tunnel_trial:actuator_main']})
