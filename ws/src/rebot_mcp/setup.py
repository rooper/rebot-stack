from setuptools import setup

setup(
    name="rebot_mcp",
    version="0.1.0",
    packages=["rebot_mcp"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/rebot_mcp"]),
                ("share/rebot_mcp", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    license="Apache-2.0",
    entry_points={"console_scripts": ["rebot_mcp = rebot_mcp.server:main"]},
)
