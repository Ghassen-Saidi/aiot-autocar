from setuptools import setup

package_name = 'aiot_autocar_desktop'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/desktop_navigation.launch.py',
            'launch/autonomous_exploration.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'control=aiot_autocar_desktop.control:main',
        'explore=aiot_autocar_desktop.explore_setup:main',
        'frontier_explorer=aiot_autocar_desktop.frontier_explorer:main',
    ]},
)
