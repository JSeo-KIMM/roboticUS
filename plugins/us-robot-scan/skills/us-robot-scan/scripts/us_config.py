"""
Site configuration for the us-robot-scan scripts.

Search order for the YAML file:
  1. $US_ROBOT_CONFIG
  2. ./us_robot_config.yaml   (current working directory, i.e. the experiment folder)
  3. config.yaml next to this file
Copy config.example.yaml and fill in your robot / sensor / camera / probe values.
"""
import os

import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))


def config_path():
    for p in (os.environ.get("US_ROBOT_CONFIG"),
              os.path.join(os.getcwd(), "us_robot_config.yaml"),
              os.path.join(_HERE, "config.yaml")):
        if p and os.path.isfile(p):
            return p
    raise FileNotFoundError(
        "No us-robot-scan config found. Copy config.example.yaml to ./us_robot_config.yaml "
        "(or set US_ROBOT_CONFIG) and fill in your setup.")


def load():
    with open(config_path()) as f:
        return yaml.safe_load(f)
