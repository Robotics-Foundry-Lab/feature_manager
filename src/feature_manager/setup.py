from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'feature_manager'


def web_files():
    """Every file below web/ except the top level (listed above), folder by folder."""
    out = []
    for root, _dirs, files in sorted(os.walk('web')):
        if root == 'web':
            continue
        paths = [os.path.join(root, f) for f in sorted(files)]
        if paths:
            out.append((os.path.join('share', package_name, root), paths))
    return out


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yml')),
        ('share/' + package_name + '/web', [f for f in glob('web/*') if os.path.isfile(f)]),
    ] + web_files(),
    install_requires=['setuptools', 'PyYAML', 'docker', 'fastapi', 'uvicorn'],
    zip_safe=True,
    maintainer='ros',
    maintainer_email='max.stahlke@gmail.com',
    description='Monitors the robot feature containers and starts/stops them with options '
                'from a web UI and ROS topics.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'feature_manager = feature_manager.main:main',
        ],
    },
)
