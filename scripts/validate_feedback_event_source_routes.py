#!/usr/bin/env python3
"""Require one benchmark route for the current single-route trace exporter."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def validate_routes(path):
    root = ET.parse(Path(path)).getroot()
    if root.tag != 'routes' or len(root.findall('route')) != 1:
        raise ValueError('automatic event-source export currently requires exactly one benchmark route')


if __name__ == '__main__':
    try:
        if len(sys.argv) != 2:
            raise ValueError('expected one routes XML path')
        validate_routes(sys.argv[1])
    except (OSError, ET.ParseError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
