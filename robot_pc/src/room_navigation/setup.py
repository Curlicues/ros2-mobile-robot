from setuptools import setup

setup(
    name='room_navigation',
    version='0.1.0',
    packages=['room_navigation'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/room_navigation']),
        ('share/room_navigation', ['package.xml']),
        ('share/room_navigation/behavior_trees', ['behavior_trees/search_arrival.xml']),
    ],
    install_requires=['setuptools', 'PyYAML'],
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': [
        'room_dispatcher = room_navigation.dispatcher:main',
        'room_preview = room_navigation.preview:main',
        'room_snapshot = room_navigation.snapshot:main',
    ]},
)
