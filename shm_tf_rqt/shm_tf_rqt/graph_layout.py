# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Compute a directed graph layout without accessing Qt objects."""

from dataclasses import dataclass
import subprocess


@dataclass(frozen=True)
class GraphLayout:
    """Node rectangles and cubic edge paths in scene coordinates."""

    nodes: dict[str, tuple[float, float, float, float]]
    edges: list[tuple[str, str, list[tuple[float, float]]]]


def frame_label(name):
    """Keep control characters visible without sending them to the renderer."""
    return ''.join(char if char.isprintable() else repr(char)[1:-1] for char in name)


def layout_graph(topology):
    """Ask Graphviz for geometry. Only generated IDs are used in graph edges."""
    if not topology:
        return GraphLayout({}, [])
    identifiers = {name: f'n{i}' for i, name in enumerate(sorted(topology))}
    names = {identifier: name for name, identifier in identifiers.items()}
    lines = [
        'digraph TF {',
        'graph [rankdir=LR, nodesep=0.18, ranksep=0.48];',
        'node [shape=box, fontname="sans-serif", fontsize=11, margin="0.16,0.10"];',
    ]
    for name, identifier in identifiers.items():
        label = frame_label(name).replace('\\', '\\\\').replace('"', '\\"')
        lines.append(f'{identifier} [label="{label}"];')
    for name, identifier in identifiers.items():
        parent = topology[name]
        if parent in identifiers:
            lines.append(f'{identifiers[parent]} -> {identifier};')
    lines.append('}')
    result = subprocess.run(
        ['dot', '-Tplain'], input='\n'.join(lines), encoding='utf-8',
        capture_output=True, check=True, timeout=5,
    )

    # Graphviz emits inches with the origin at the lower left. Qt uses scene units
    # from the upper left. The label itself comes from the registry.
    nodes, edges = {}, []
    height = 0.0
    for line in result.stdout.splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == 'graph':
            height = float(fields[3])
        elif fields[0] == 'node':
            x, y, width, depth = map(float, fields[2:6])
            nodes[names[fields[1]]] = (
                72 * (x - width / 2), 72 * (height - y - depth / 2),
                72 * width, 72 * depth,
            )
        elif fields[0] == 'edge':
            length = int(fields[3])
            coordinates = map(float, fields[4:4 + 2 * length])
            points = [(72 * x, 72 * (height - y)) for x, y in zip(coordinates, coordinates)]
            edges.append((names[fields[1]], names[fields[2]], points))
    return GraphLayout(nodes, edges)
