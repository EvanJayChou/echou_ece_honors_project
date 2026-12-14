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
        # NRP batch stages: retrain evaluation (LPIPS pulls in torch/torchvision), S3 store
        'offline': ['opencv-python-headless', 'rosbags>=0.10', 'scipy', 'lpips', 'boto3',
                    'matplotlib'],   # matplotlib: eval-map figures (Agg, headless)
        # uploading bags to the NRP S3 bucket (gs-explore store put)
        's3': ['boto3'],
        # GPU training/rendering; the NRP image compiles gsplat itself instead
        'train': ['torch>=2.1', 'gsplat==1.5.3'],
        # gs-explore view (browser splat viewer)
        'view': ['viser==1.1.1'],
        'test': ['pytest'],
    },
    zip_safe=False,
    maintainer='evanc',
    maintainer_email='evan.chou@live.com',
    description='Onboard 3DGS / view-count NBV planner and the NRP batch reconstruction pipeline.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gs-explore = gs_explore.cli:main',
            'explorer_node = gs_explore.ros.explorer_node:main',   # needs rclpy
            'live_mapper_node = gs_explore.ros.live_mapper_node:main',
        ],
    },
)
