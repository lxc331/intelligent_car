"""Map directed road labels to the final path without changing any waypoint."""
import math

from carapp.core.road_smoothing import MAX_NODE_GAP


def _junction_indices(path, vertices):
    """Walk in travel order; smoothed junctions can miss the node by up to 5 cm."""
    if len(vertices) > len(path):
        return None
    indices = [0]
    for vertex in vertices[1:-1]:
        # The first local visit wins, even when a later lap is closer.
        i = indices[-1] + 1
        while i < len(path) - 1 and math.dist(path[i][:2], vertex[:2]) > MAX_NODE_GAP + .0001:
            i += 1
        if i == len(path) - 1:
            return None
        while (i + 1 < len(path) - 1 and
               math.dist(path[i+1][:2], vertex[:2]) < math.dist(path[i][:2], vertex[:2])):
            i += 1
        indices.append(i)
    indices.append(len(path) - 1)
    return indices


def turn_profile(network, labels, vertices, path):
    """One letter per segment: L/R, straight S, bend approach A, or unknown ?.

    A graph with no turn annotations is a legacy graph, not an all-straight
    graph. Partial edges in a point-picked route can also be off the graph.
    """
    if (not labels or len(labels) < 2 or len(labels) != len(vertices) or
            not callable(getattr(network, 'turn', None)) or
            not any(getattr(node, "turns", ()) for node in network)):
        return None
    indices = _junction_indices(path, vertices)
    if indices is None:
        return None
    parts = []
    nodes = network.nodes
    for a, b, first, last in zip(labels, labels[1:], indices, indices[1:]):
        tag = '?'
        if a is not None and b is not None:
            try:
                source, target = int(a), int(b)
            except (ValueError, TypeError, OverflowError):
                return None
            if source in nodes and target in nodes[source].to:
                direction = network.turn(source, target)
                tag = {'left': 'L', 'right': 'R', None: 'S'}[direction]
        parts.append(tag * (last - first))
    # Keep the last *road edge* distinct from earlier collinear edges, even
    # after smoothing and resampling. A closed lap can turn across its gate.
    for i, part in enumerate(parts):
        if not part.startswith('S'):
            continue
        if i + 1 == len(parts) and labels[-1] != labels[0]:
            continue
        if parts[(i + 1) % len(parts)].startswith(('L', 'R')):
            parts[i] = 'A' * len(part)
    profile = ''.join(parts)
    return profile if profile.strip('?') else None
