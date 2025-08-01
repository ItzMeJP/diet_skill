import os
from glob import glob
from setuptools import setup

package_name = 'diet_estimation_skill_client'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('launch/*.launch.py'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='todo@todo.todo',
    description='The diet_estimation_skill_client package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'diet_estimation_skill_client = diet_estimation_skill_client.diet_estimation_skill_client:main',
        ],
    },
)
