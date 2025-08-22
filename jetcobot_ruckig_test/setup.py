from setuptools import setup
package_name = 'jetcobot_ruckig_test'
setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/limits.yaml', 'config/waypoints.yaml']),
    ],
    install_requires=['setuptools','ament_index_python','pyyaml'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Ruckig smoothing -> pymycobot (Python)',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'ruckig_stream = jetcobot_ruckig_test.ruckig_stream:main',
    ]},
)
