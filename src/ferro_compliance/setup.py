from setuptools import setup

package_name = "ferro_compliance"
setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Akshay",
    maintainer_email="akshay@example.com",
    description="FERRO compliance tests",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "ferro_compliance = ferro_compliance.runner:main",
        "ferro_limits = ferro_compliance.runner:limits_main",
    ]},
)
