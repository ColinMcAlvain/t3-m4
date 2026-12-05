from setuptools import setup

setup(
    name='t3_m4_control',
    version='0.0.0',
    packages=['t3_m4_control'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/t3_m4_control']),
        ('share/t3_m4_control', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='todo@todo.todo',
    description='RViz-only kinematic deployment and articulation prototype.',
    license='TODO',
    entry_points={'console_scripts': [
        'articulation_gui = t3_m4_control.articulation_gui:main',
    ]},
)
