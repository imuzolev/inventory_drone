from setuptools import setup

package_name = 'kpi_recorder'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/kpi_recorder.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='drone_new_method',
    maintainer_email='dev@drone-new-method.local',
    description='Mission KPI recorder: slot-level and mission-level metrics to CSV',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'kpi_recorder_node = kpi_recorder.kpi_recorder_node:main',
        ],
    },
)
