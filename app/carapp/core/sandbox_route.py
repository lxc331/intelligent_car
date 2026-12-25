"""Shortest permitted road route with a checked connector from actual pose."""
from dataclasses import dataclass
import math
from carapp.core.road_network import RoadNetwork,RoadNode
from carapp.core.navigation_path import interpolate, swept_clear
from carapp.core.road_smoothing import fixed_junctions, smooth_road_path
from carapp.core.route_turns import turn_profile


@dataclass(frozen=True)
class RoadRoute:
    points: tuple
    nodes: tuple
    edges: tuple
    length: float
    turn_profile: str = None


MAX_EDGE_MIN_WIDTH=.20


def _joined_route(current, entry, graph, ids, observed, keepout, footprint, source, first_id):
    """Keep the actual approach heading for the existing U-turn guard."""
    first = entry[0]
    follow = graph.dense_path(ids, step=.03) if len(ids) > 1 else ()
    # The projection may already be the target of the first edge.
    # In that case the incoming edge is behind us, not our departure heading.
    path = follow if len(entry) == 1 and follow else entry + follow[1:]
    labels = ids if len(entry) == 1 else (None,) + ids
    # A projection is not a junction for smoothing, but any remaining part
    # of the incoming edge still inherits its speed annotation.
    profile_labels = ids if len(entry) == 1 else (first_id,) + ids
    vertices = [first] + [graph.node(i).pose for i in labels[1:]]
    if math.dist(current[:2], first[:2]) > 1e-6:
        yaw = math.atan2(first[1] - current[1], first[0] - current[0])
        connector = interpolate(((current[0], current[1], yaw), first))
        path = connector if len(path) == 1 else connector[:-1] + path
        vertices.insert(0, current)
        labels = (None,) + labels
        profile_labels = (None,) + profile_labels
    fixed = fixed_junctions(graph, labels)
    if len(labels) > 1 and labels[1] is None:
        fixed.add(1)  # Preserve the exact projection, possibly a stop at a light.
    path = smooth_road_path(path, vertices, grid=observed, keepout=keepout,
                            footprint=footprint, fixed=fixed)
    return path, turn_profile(source, profile_labels, vertices, path)


def plan_route(project,current,goal,*,blocked=(),max_entry=.25,footprint=None):
    source=project.network;keepout=project.keepout.grid;observed=project.localization.grid
    footprint=tuple(footprint or project.metadata.get('footprint') or (.20,.10,.09))
    min_width=max(MAX_EDGE_MIN_WIDTH,2.*footprint[2]+.02)
    disabled=set() if project.metadata['narrow_enabled'] else set(project.metadata['narrow_nodes'])
    blocked=set(tuple(edge) for edge in blocked)
    nodes=[]
    for node in source:
        targets=[]
        for target in node.to:
            if node.id in disabled or target in disabled or (node.id,target) in blocked:continue
            if project.metadata['edge_widths'].get('%d:%d'%(node.id,target),0.) < min_width:continue
            other=source.node(target);yaw=math.atan2(other.y-node.y,other.x-node.x)
            path=((node.x,node.y,yaw),(other.x,other.y,yaw))
            if swept_clear(keepout,path,footprint) and swept_clear(observed,path,footprint):targets.append(target)
        nodes.append(RoadNode(node.id,node.x,node.y,node.yaw,tuple(targets),node.name,
                              node.traffic_light,node.curves,getattr(node, 'turns', ()),
                              getattr(node, 'pickup_point', False),
                              getattr(node, 'dropoff_point', False)))
    graph=RoadNetwork(nodes)
    candidates=[]
    for first in graph:
        for target in first.to:
            edge_points=graph.edge_points(first.id,target,step=.03)
            nearest=min(edge_points,key=lambda point:math.dist(current[:2],point[:2]))
            projection=nearest
            if math.dist(current[:2],projection[:2])>max_entry:continue
            try:ids=graph.shortest_path(target,goal)
            except ValueError:continue
            entry=edge_points[edge_points.index(nearest):]
            try:
                path, profile = _joined_route(current, entry, graph, ids, observed, keepout,
                                              footprint, source, first.id)
            except ValueError:
                continue
            distance=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
            edges=((first.id,target),)+tuple(zip(ids,ids[1:]))
            candidates.append(RoadRoute(path,(first.id,)+ids,edges,distance,profile))
    if not candidates:
        raise ValueError('当前位姿到目标没有整车可通行的道路路径；请检查配准、道路宽度或封闭路段')
    return min(candidates,key=lambda route:(route.length,route.nodes))
