from setuptools import setup

NAME = 'console'

setup(
    name=NAME,
    version='0.1.0',
    packages=[NAME],
    package_data={NAME: ['web/*.html']},
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{NAME}']),
        (f'share/{NAME}', ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},  # Makes `colcon test` use pytest.
    entry_points={'console_scripts': [f'{NAME} = {NAME}.node:main']},
)
