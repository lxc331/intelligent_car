"""Read the overview map and project its directed road network into image coordinates."""

from __future__ import annotations

from base64 import b64encode
from io import BytesIO

from PIL import Image

from app_sandbox.core.map_data import world_to_grid
from app_sandbox.core.sandbox_project import load_project


def load_dashboard_map(project_path):
    project = load_project(project_path)
    map_data = project.localization
    network = project.network
    grid = {"origin": map_data.origin, "resolution": map_data.resolution}

    def image_point(x, y):
        column, row = world_to_grid(grid, x, y)
        return [round(column, 3), round(map_data.height - row, 3)]

    with Image.open(BytesIO(map_data.image_bytes)) as image:
        # Occupied, unknown and free cells use the same palette as the
        # overview. Preserve hard cell boundaries when the browser scales it.
        image = image.convert("P")
        palette = [(8, 21, 36)] * 128 + [(30, 54, 72)] * 126 + [(54, 81, 98)] * 2
        image.putpalette([channel for color in palette for channel in color])
        png = BytesIO()
        image.save(png, format="PNG", optimize=True)

    nodes = [
        {"id": node.id, "point": image_point(node.x, node.y), "signal": node.traffic_light}
        for node in network
    ]
    edges = []
    for source, target, _length in network.edges():
        edge = {"source": source, "target": target}
        control = network.curve(source, target)
        if control is not None:
            edge["control"] = image_point(*control)
        edges.append(edge)

    return {
        "project_id": project.metadata["id"],
        "frame_id": "map",
        "origin": map_data.origin,
        "resolution": map_data.resolution,
        "width": map_data.width,
        "height": map_data.height,
        "image": "data:image/png;base64," + b64encode(png.getvalue()).decode("ascii"),
        "nodes": nodes,
        "edges": edges,
    }
