from glob import glob
from setuptools import setup

package_name = "ferro_driver"
setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Akshay",
    maintainer_email="akshay@example.com",
    description="Real-arm driver for FERRO (Honpine CR-12E): CANalyst-II CANopen bridge + CAN doctor",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "can_bridge = ferro_driver.can_bridge:main",
        "can_doctor = ferro_driver.doctor_entry:main",
        "ferro_session = ferro_driver.session:main",
        "ferro_zero_panel = ferro_driver.zero_panel:main",
    ]},
)
