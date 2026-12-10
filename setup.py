from setuptools import setup
package_name = 'robotics_app'
setup(name=package_name, version='0.1.0', packages=[package_name], data_files=[
 ('share/ament_index/resource_index/packages', ['resource/robotics_app']),
 ('share/robotics_app', ['package.xml']),
 ('share/robotics_app/config', ['config/TwoGrip-TG200-IODD1.1.xml', 'config/ur5e_minimal.urdf']),
], install_requires=['setuptools'], zip_safe=True, maintainer='Assessment Candidate', maintainer_email='candidate@example.invalid', description='ROS 2 Lyrical TG-200 MQTT pick-and-place assessment', license='Apache-2.0', entry_points={'console_scripts':[
 'vision_publisher_node = robotics_app.vision_node:main',
 'gripper_iodd_node = robotics_app.gripper_node:main',
 'pick_place_node = robotics_app.pick_place_node:main',
]})
