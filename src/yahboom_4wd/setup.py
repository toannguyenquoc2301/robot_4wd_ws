from glob import glob
from setuptools import setup

setup(
    name='yahboom_4wd',
    version='0.0.0',
    packages=['yahboom_4wd'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/yahboom_4wd']),
        ('share/yahboom_4wd', ['package.xml']),
        ('share/yahboom_4wd/launch', glob('launch/*.launch.py')),
        ('share/yahboom_4wd/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    maintainer='Nguyen Quoc Toan',
    maintainer_email='noreply@example.invalid',
    description='Yahboom 4WD serial bridge, SLAM Toolbox and Nav2 for Jazzy',
    license='MIT',
    entry_points={'console_scripts': [
        'motion_bridge = yahboom_4wd.motion_bridge:main',
        'gamepad = yahboom_4wd.gamepad:main',
        'workflow = yahboom_4wd.workflow:main',
        'start = yahboom_4wd.start:main',
        'filter_map = yahboom_4wd.map_filter:main',
        'map_display = yahboom_4wd.map_display:main',
        'calibrate = yahboom_4wd.start:calibrate_main',
    ]},
)
