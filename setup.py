from setuptools import setup, find_packages

setup(
    name="prm_planner",
    version="0.1.0",
    description=(
        "PRM path planning and path shortcutting for 2-D environments, "
        "based on the OSR Robotics course (osrobotics.org)."
    ),
    author="OSR Robotics / prm_planner contributors",
    python_requires=">=3.9",
    packages=find_packages(),
    install_requires=[
        "numpy>=1.23",
        "matplotlib>=3.5",
        "networkx>=2.8",
    ],
    classifiers=[
        "Programming Language :: Python :: 3",
        "License :: OSI Approved :: MIT License",
        "Topic :: Scientific/Engineering :: Artificial Intelligence",
    ],
)
