#!/usr/bin/env python3
"""Write a per-robot copy of a Nav2 or slam_toolbox params file and print its path.

Without a namespace and an initial pose the original path is printed unchanged.
"""
import argparse
import os
import tempfile

import yaml


def set_scan_topic(node, namespace):
    # A relative topic would resolve to /<ns>/local_costmap/scan, so use the full name.
    if not isinstance(node, dict):
        return
    for value in node.values():
        if isinstance(value, dict):
            for key in ('topic', 'scan_topic'):
                if value.get(key) == '/scan':
                    value[key] = f'/{namespace}/scan'
            set_scan_topic(value, namespace)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--params-file', required=True)
    parser.add_argument('--namespace', default='')
    parser.add_argument('--x', type=float, default=0.0)
    parser.add_argument('--y', type=float, default=0.0)
    parser.add_argument('--yaw', type=float, default=0.0)
    args = parser.parse_args()

    namespace = args.namespace.strip('/')
    has_pose = any((args.x, args.y, args.yaw))
    if not namespace and not has_pose:
        print(args.params_file, end='')
        return

    with open(args.params_file, encoding='utf-8') as f:
        params = yaml.safe_load(f)

    # The file may already have the namespace as its root key.
    nodes = params[namespace] if namespace in params else params
    if namespace:
        set_scan_topic(nodes, namespace)
        params = {namespace: nodes}
    if has_pose:
        amcl = nodes['amcl']['ros__parameters']
        amcl['set_initial_pose'] = True
        amcl['initial_pose'] = {'x': args.x, 'y': args.y, 'z': 0.0, 'yaw': args.yaw}

    prefix = f"nav2_params_{namespace.replace('/', '_') or 'robot'}_"
    fd, path = tempfile.mkstemp(prefix=prefix, suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(params, f, allow_unicode=True)
    print(path, end='')


if __name__ == '__main__':
    main()
