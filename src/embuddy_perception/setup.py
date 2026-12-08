from setuptools import setup

setup(
    name='embuddy_perception', version="0.1.0", packages=['embuddy_perception'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/embuddy_perception']), ('share/embuddy_perception', ['package.xml']), ('share/embuddy_perception/config', ['config/t800_head_chain.json','config/t800pro_head_chain.json'])],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Embuddy", maintainer_email="maintainer@example.invalid",
    description='Read-only Odin2 sensor diagnostics', license="TODO",
    entry_points={"console_scripts": ['odin_inspector = embuddy_perception.odin_inspector:main', 'head_mount_audit = embuddy_perception.head_mount_audit:main', 'time_domain_audit = embuddy_perception.time_domain_audit:main']},
)
