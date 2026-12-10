from setuptools import find_packages, setup
from glob import glob

package_name = 'nao_webots'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/nao_webots/worlds', glob('worlds/*.wbt')),
        ('share/nao_webots/resource', glob('resource/*.urdf')),
        ('share/nao_webots/launch', glob('launch/*.py')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='andre',
    maintainer_email='andre@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'nao_driver = nao_webots.nao_driver:main',
        ],
    },
)
