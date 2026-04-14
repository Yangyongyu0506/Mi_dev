from setuptools import setup

package_name = "my_slam_py"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/map_web_server.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="mi",
    maintainer_email="mi@todo.todo",
    description="TODO: Package description",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "slam_client = my_slam_py.slam_client:main",
            "map_web_server = my_slam_py.map_web_server:main",
        ],
    },
)
