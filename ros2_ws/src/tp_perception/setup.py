from setuptools import setup

setup(
    name='tp_perception',
    version='0.1.0',
    packages=['tp_perception'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/tp_perception']),
                ('share/tp_perception', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['tp_percep_node = tp_perception.tp_percep_node:main']},
)
