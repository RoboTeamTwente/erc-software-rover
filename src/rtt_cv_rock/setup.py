from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'rtt_cv_rock'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.[pxy][yma]*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools>=30.3.0,<80', 'ultralytics', 'numpy<2'],
    zip_safe=True,
    maintainer='amir_frf',
    maintainer_email='amir.fr82@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cv_rock_node = rtt_cv_rock.cv_node:main',
        ],
    },
)
