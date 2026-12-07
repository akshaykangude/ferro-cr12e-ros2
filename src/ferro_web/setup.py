from glob import glob
from setuptools import setup

package_name = "ferro_web"
setup(
    name=package_name,
    version="3.0.5",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/web", glob("web/*")),
        ("share/" + package_name + "/systemd", glob("systemd/*")),
        ("share/" + package_name + "/docs", glob("docs/*")),
        ("share/" + package_name + "/demo", glob("demo/*.json")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Akshay",
    maintainer_email="akshay@example.com",
    description="FERRO operator web page (user data only)",
    license="Proprietary",
    entry_points={"console_scripts": ["ferro_web = ferro_web.ros_node:main"]},
)
