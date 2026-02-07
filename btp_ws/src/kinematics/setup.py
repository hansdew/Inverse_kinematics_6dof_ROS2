from setuptools import find_packages, setup

package_name = 'kinematics'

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
    maintainer='hansraj',
    maintainer_email='hansrajdew@kgpian.iitkgp.ac.in',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "dh_parameters=kinematics.dh_parameters:main",
            "thetas=kinematics.thetas:main",
            "forward_kinematics=kinematics.forward_kinematics:main",
            "inverse_kinematics=kinematics.inverse_kinematics:main",
            "manual_inverse_kinematics_control=kinematics.manual_inverse_kinematics_control:main"
        ],
    },
)
