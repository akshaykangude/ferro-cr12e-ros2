from glob import glob
from setuptools import setup

package_name = "ferro_sdk"
setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/examples", glob("examples/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Akshay",
    maintainer_email="akshay@example.com",
    description="FERRO SDK: Python API (Ferro class) + ferro_api node (ROS services + REST/JSON)",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "ferro_api = ferro_sdk.api_node:main",
        "ferro_cli = ferro_sdk.cli:main",
        "ferro_jog = ferro_sdk.jog:main",
        "ferro_plan_watch = ferro_sdk.plan_watch:main",
        "ferro_goal_gate = ferro_sdk.goal_gate:main",
        "ferro_workspace = ferro_sdk.workspace:main",
    ]},
)
