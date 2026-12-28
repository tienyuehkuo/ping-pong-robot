from setuptools import setup

NAME = 'gazebo_cameras'

setup(
    name=NAME,
    version='0.1.0',
    packages=[NAME],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{NAME}']),
        (f'share/{NAME}', ['package.xml']),
        (f'share/{NAME}/config', ['config/cameras.yaml', 'config/flight_estimator.yaml']),
        (f'share/{NAME}/launch', ['launch/watch_ball.launch.py']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},  # Makes `colcon test` use pytest.
    entry_points={'console_scripts': [f'{NAME} = {NAME}.node:main']},
)
