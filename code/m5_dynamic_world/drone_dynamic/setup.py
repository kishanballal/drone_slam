from glob import glob
from setuptools import setup

package_name = 'drone_dynamic'

setup(
    name=package_name,
    version='0.5.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/models/person_walker', glob('models/person_walker/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kishan Ballal',
    maintainer_email='kishanrajballal22@gmail.com',
    description='M5: rescue site with walking people and still victims, dynamic mapping',
    license='MIT',
    entry_points={
        'console_scripts': [
            'cloud_people_filter = drone_dynamic.cloud_people_filter:main',
            'people_tracker = drone_dynamic.people_tracker:main',
        ],
    },
)
