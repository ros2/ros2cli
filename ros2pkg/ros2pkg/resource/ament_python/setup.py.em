from setuptools import find_packages, setup

package_name = '@project_name'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer=@(repr(maintainer_name)),
    maintainer_email=@(repr(maintainer_email)),
    description=@(repr(package_description)),
    license=@(repr(package_license)),
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
@[if node_name]@
            '@node_name = @project_name.@node_name:main'
@[end if]@
        ],
    },
)
