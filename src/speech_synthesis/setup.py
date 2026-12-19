from setuptools import find_packages, setup

package_name = 'speech_synthesis'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hariz',
    maintainer_email='harizhakim85@gmail.com',
    description='Publishes a spoken greeting through sound_play.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'speech_synthesis_node = speech_synthesis.speech_synthesis_node:main',
            'tts_node = speech_synthesis.tts_node:main',
        ],
    },
)
