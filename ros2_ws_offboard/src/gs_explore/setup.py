from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'gs_explore'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    python_requires='>=3.10',
    install_requires=['setuptools', 'numpy', 'pyyaml'],
    extras_require={
        # export + align: no torch, no GPU (runs on a laptop)
        'export': ['opencv-python-headless', 'rosbags>=0.10', 'scipy'],
        # retrain evaluation (LPIPS pulls in torch/torchvision)
        'offline': ['opencv-python-headless', 'rosbags>=0.10', 'scipy', 'lpips'],
        # GPU training/rendering; the NRP image compiles gsplat itself instead
        'train': ['torch>=2.1', 'gsplat==1.5.3'],
        'test': ['pytest'],
    },
    zip_safe=False,
    maintainer='evanc',
    maintainer_email='evan.chou@live.com',
    description='Off-board 3DGS mapper, GauSS-MI-style view scoring and offline retrain pipeline.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gs-explore = gs_explore.cli:main',
        ],
    },
)
