from pathlib import Path

from setuptools import find_packages, setup

package_name = "telegram_ros"

package_share = Path("share", package_name)

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages("src"),
    package_dir={"": "src"},
    data_files=[
        (
            Path("share", "ament_index", "resource_index", "packages").as_posix(),
            [Path("resource", package_name).as_posix()],
        ),
        (package_share.as_posix(), ["package.xml"]),
    ],
    scripts=["scripts/telegram_ros_bridge"],
    python_requires=">=3.8",
    install_requires=["setuptools"],
    zip_safe=True,
    author="Rein Appeldoorn",
    author_email="reinzor@gmail.com",
    maintainer="Matthijs van der Burgh",
    maintainer_email="MatthijsBurgh@outlook.com",
    description="Bridge between a Telegram conversation and ROS 2",
    license="MIT",
    extras_require={"test": ["pytest"]},
)
