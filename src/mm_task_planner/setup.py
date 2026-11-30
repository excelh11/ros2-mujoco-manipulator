from setuptools import find_packages, setup

package_name = "mm_task_planner"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/locations.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="excelh11",
    maintainer_email="aiexcelh11@gmail.com",
    description="Pick and place task node, natural language task manager and web dashboard.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pick_place_node = mm_task_planner.pick_place_node:main",
            "llm_task_manager = mm_task_planner.llm_task_manager:main",
            "web_dashboard = mm_task_planner.web_dashboard:main",
        ],
    },
)
