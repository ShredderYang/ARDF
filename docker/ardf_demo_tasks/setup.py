from setuptools import setup

NAME = 'ardf_demo_tasks'
NODES = ['first', 'second', 'third', 'fourth', 'fifth', 'end']

setup(
    name=NAME,
    version='0.0.1',
    packages=[NAME],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + NAME]),
        ('share/' + NAME, ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [f'{n} = {NAME}.task:{n}' for n in NODES],
    },
)
