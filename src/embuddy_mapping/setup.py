from setuptools import setup

setup(
    name='embuddy_mapping', version="0.1.0", packages=['embuddy_mapping'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/embuddy_mapping']), ('share/embuddy_mapping', ['package.xml'])],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Embuddy", maintainer_email="maintainer@example.invalid",
    description='Odometry-aligned point-cloud capture; not full SLAM', license="TODO",
    entry_points={"console_scripts": ['cloud_accumulator = embuddy_mapping.cloud_accumulator:main', 'mapping_session = embuddy_mapping.mapping_session:main', 'map_localizer = embuddy_mapping.map_localizer:main', 'cloud_filter = embuddy_mapping.cloud_filter_node:main']},
)
