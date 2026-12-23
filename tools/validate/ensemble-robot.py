#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Copy an SDF while replacing only the requested sim element text."""
import json
import re
import sys
from pathlib import Path
from xml.parsers import expat

source, destination, seed, vibration, noise = sys.argv[1:]
data = Path(source).read_bytes()
parser = expat.ParserCreate()
stack = []
found = {'sim:noise_seed': [], 'sim:noise_enabled': [], 'vibration': []}
opening = re.compile(rb'''<(?:[^>"']|"[^"]*"|'[^']*')*>''')

def start(name, attrs):
    key = 'vibration' if name == 'sim:enabled' and any(parent == 'sim:vibration' for parent, _ in stack) else name
    if key in found:
        match = opening.match(data, parser.CurrentByteIndex)
        if not match or match.group().rstrip().endswith(b'/>'):
            raise ValueError(f'{key} must have text content')
        found[key].append([match.end(), None])
    stack.append((name, key))

def end(name):
    _, key = stack.pop()
    if key in found:
        found[key][-1][1] = parser.CurrentByteIndex

parser.StartElementHandler = start
parser.EndElementHandler = end
try:
    parser.Parse(data, True)
    replacements = [('sim:noise_seed', str(24301 + int(seed)))]
    if vibration == '1': replacements.append(('vibration', 'true'))
    if noise == '1': replacements.append(('sim:noise_enabled', 'true'))
    edits = []
    for key, value in replacements:
        if len(found[key]) != 1:
            raise ValueError(f'expected exactly one {key} element; found {len(found[key])}')
        a, b = found[key][0]
        if b is None or b'<' in data[a:b]:
            raise ValueError(f'{key} must contain only text')
        edits.append((a, b, value.encode()))
    if destination != '-':
        for a, b, value in sorted(edits, reverse=True):
            data = data[:a] + value + data[b:]
        Path(destination).write_bytes(data)
        Path(destination).with_name('robot-settings.json').write_text(json.dumps({
            'noise_seed': 24301 + int(seed), 'vibration': vibration == '1', 'noise': noise == '1'
        }) + '\n')
except (ValueError, expat.ExpatError) as error:
    raise SystemExit(f'robot model: {error}')
