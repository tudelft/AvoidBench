#!/usr/bin/env python3
"""Write a task file derived from the repository's one: make_config.py SRC DST key=value ..."""
import sys

import yaml

with open(sys.argv[1]) as stream:
    cfg = yaml.safe_load(stream)
for item in sys.argv[3:]:
    path, value = item.split("=", 1)
    node = cfg
    keys = path.split(".")
    for key in keys[:-1]:
        node = node[key]
    node[keys[-1]] = yaml.safe_load(value)
with open(sys.argv[2], "w") as stream:
    yaml.safe_dump(cfg, stream)
