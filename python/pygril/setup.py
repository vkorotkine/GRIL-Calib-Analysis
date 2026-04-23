from setuptools import setup, find_packages

setup(
    name="pygril",
    version="0.0.1",
    description="A package to orchestrate gril calib runs and postprocess results.",
    packages=find_packages(),
    install_requires=[
        "numpy>=1.21.2",
        "scipy>=1.7.1",
        "matplotlib>=3.4.3",
        "seaborn>=0.11.2",
    ],
    url="https://bitbucket.org/decargroup/radar_mapping",
)
