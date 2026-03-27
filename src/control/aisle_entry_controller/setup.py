from setuptools import setup

package_name = 'aisle_entry_controller'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/aisle_entry_controller.launch.py']),
        ('share/' + package_name + '/config',
            ['config/aisle_entry_controller_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='drone_new_method',
    maintainer_email='dev@drone-new-method.local',
    description='Handover controller: Nav2 → RackFollower at aisle entry',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'aisle_entry_controller_node = aisle_entry_controller.aisle_entry_controller_node:main',
        ],
    },
)
