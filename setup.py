import re
from pathlib import Path
from glob import glob

from setuptools import setup


package_name = 'armdoc'

# PyPI shows the README; relative links are made absolute so they work there
_url = 'https://github.com/darshmenon/armdoc'
_readme = (Path(__file__).parent / 'README.md').read_text(encoding='utf-8')
_readme = re.sub(r'(!\[[^\]]*\]\()(?!https?:|#)', rf'\1{_url}/raw/main/', _readme)
_readme = re.sub(r'((?<!!)\[[^\]]*\]\()(?!https?:|#|mailto:)', rf'\1{_url}/blob/main/', _readme)

setup(
    name=package_name,
    version='0.6.3',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='darshmenon',
    maintainer_email='darshmenon02@gmail.com',
    description='Attach to a running ros2_control / MoveIt 2 arm and say why it is not moving.',
    long_description=_readme,
    long_description_content_type='text/markdown',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['armdoc = armdoc.cli:main']},
)
