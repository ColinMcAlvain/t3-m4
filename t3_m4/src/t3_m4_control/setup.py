from setuptools import setup

setup(
    name='t3_m4_control',
    version='0.0.0',
    packages=['t3_m4_control'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/t3_m4_control']),
        ('share/t3_m4_control', ['package.xml']),
        ('share/t3_m4_control/config', [
            'config/controllers.yaml',
            'config/twist_mux.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='todo@todo.todo',
    description='T3-M4 articulation and controller configuration.',
    license='TODO',
    entry_points={'console_scripts': [
        'articulation_gui = t3_m4_control.articulation_gui:main',
    ]},
)
