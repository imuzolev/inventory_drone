#!/usr/bin/env python3
"""Check twist_mux config file existence and content."""
import os
from ament_index_python.packages import get_package_share_directory

d = get_package_share_directory("twist_mux_config")
p = os.path.join(d, "config", "twist_mux.yaml")
print(f"Path: {p}")
print(f"Exists: {os.path.exists(p)}")
if os.path.exists(p):
    with open(p) as f:
        print(f.read())
else:
    print("LISTING dir:")
    for root, dirs, files in os.walk(d):
        for fn in files:
            print(os.path.join(root, fn))
