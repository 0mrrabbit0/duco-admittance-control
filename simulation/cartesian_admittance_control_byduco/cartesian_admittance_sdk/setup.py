from setuptools import setup, find_packages

setup(
    name="cartesian_admittance_sdk",
    version="1.0.0",
    description="SDK for Cartesian Admittance Control on Robotic Arms with F/T Sensors",
    author="Gemini Assistant",
    packages=find_packages(),
    install_requires=[
        "numpy>=1.20.0"
    ],
    python_requires=">=3.8",
)
