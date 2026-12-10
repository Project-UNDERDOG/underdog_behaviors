from glob import glob
import os
from setuptools import find_packages, setup
from glob import glob

package_name = 'underdog_behaviors'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rivques',
    maintainer_email='github@rivques.dev',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'orchestrator = underdog_behaviors.orchestrator:main',
            'action_recognition = underdog_behaviors.action_recognition:main',
            'navigator = underdog_behaviors.navigator:main',
            'mapper = underdog_behaviors.mapper:main'
        ],
    },
)
