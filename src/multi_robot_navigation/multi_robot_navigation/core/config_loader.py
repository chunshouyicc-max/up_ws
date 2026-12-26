#!/usr/bin/env python3
"""YAML configuration loader."""
import os
from typing import Optional, Dict, Any
import yaml


def load_yaml_config(config_file: Optional[str] = None, default_name: str = "nav_config.yaml") -> Dict[str, Any]:

    if config_file is None:
        pkg_dir = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "..")
        )
        config_file = os.path.join(pkg_dir, "config", default_name)

    if not os.path.exists(config_file):
        raise FileNotFoundError(f"Config file not found: {config_file}")

    try:
        with open(config_file, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        return cfg if cfg is not None else {}
    except yaml.YAMLError as e:
        raise RuntimeError(f"YAML parse error in {config_file}: {e}") from e
    except Exception as e:
        raise RuntimeError(f"Failed to load config {config_file}: {e}") from e
