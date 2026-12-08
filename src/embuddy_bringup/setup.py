from setuptools import setup
from glob import glob

setup(
    name='embuddy_bringup', version="0.1.0", packages=['embuddy_bringup'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/embuddy_bringup']), ('share/embuddy_bringup', ['package.xml']), ('share/embuddy_bringup/launch', glob('launch/*.launch.py')), ('share/embuddy_bringup/rviz', glob('rviz/*.rviz'))],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Embuddy", maintainer_email="maintainer@example.invalid",
    description='Bringup for Embuddy sensor and mapping preparation', license="TODO",
    entry_points={"console_scripts": []},
)
