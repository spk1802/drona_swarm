from setuptools import setup
pkg = "pluto_swarm_bridge"
setup(
    name=pkg, version="0.1.0", packages=[pkg],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + pkg]),
                ("share/" + pkg, ["package.xml"]),
                ("share/" + pkg + "/config", ["config/drones.yaml"]),
                ("share/" + pkg + "/launch", ["launch/wifi_check.launch.py"])],
    install_requires=["setuptools"], zip_safe=True, tests_require=["pytest"],
    entry_points={"console_scripts": [
        "pluto_swarm_bridge = pluto_swarm_bridge.pluto_swarm_bridge:main",
        "pluto_check = pluto_swarm_bridge.pluto_check:main",
        "pluto_wifi_setup = pluto_swarm_bridge.pluto_wifi_setup:main",
        "pluto_pid = pluto_swarm_bridge.pluto_pid:main",
    ]},
)
