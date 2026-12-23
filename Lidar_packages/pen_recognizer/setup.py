from setuptools import find_packages, setup

package_name = 'pen_recognizer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Julien',
    maintainer_email='julien@example.com',
    description='Trace et reconnaissance du stylo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pen_viewer = pen_recognizer.pen_viewer:main',
            'pen_ocr = pen_recognizer.pen_ocr:main',
        ],
    },
)
