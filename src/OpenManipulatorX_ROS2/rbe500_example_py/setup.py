from setuptools import find_packages, setup

package_name = 'rbe500_example_py'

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
    maintainer='hylander',
    maintainer_email='stevenhyland1@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'basic_robot_control = rbe500_example_py.basic_robot_control:main',
            'velocity_kinematics = rbe500_example_py.velocity_kinematics:main',
            'incremental_position = rbe500_example_py.incremental_position:main',
            'forward_kinematics = rbe500_example_py.forward_kinematics:main',
            'inverse_kinematics = rbe500_example_py.inverse_kinematics:main',
            'pick_and_lift = rbe500_example_py.pick_and_lift:main',
            'straight_line = rbe500_example_py.straight_line:main',
            'joint4_bridge = rbe500_example_py.joint4_bridge:main',
            'pd_controller = rbe500_example_py.pd_controller:main',
        ],
    },
)
