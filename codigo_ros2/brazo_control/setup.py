from setuptools import find_packages, setup

package_name = 'brazo_control'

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
    maintainer='asus',
    maintainer_email='asus@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'joint_command_node = brazo_control.joint_command_node:main',
        'trajectory_command_node = brazo_control.trajectory_command_node:main',
        'fk_monitor_node = brazo_control.fk_monitor_node:main',
        'ik_command_node = brazo_control.ik_command_node:main',
        'dls_controller_node = brazo_control.dls_controller_node:main',
        'pick_place_program_node = brazo_control.pick_place_program_node:main',
        'gripper_command_node = brazo_control.gripper_command_node:main',
        'mini_rviz_state_node = brazo_control.mini_rviz_state_node:main',
      ],
    },
)
