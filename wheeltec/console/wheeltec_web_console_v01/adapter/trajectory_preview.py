"""PC-only geometry and pursuit forecast. No ROS, transport or command publisher."""
from __future__ import annotations

import math
from route_controller import AckermannPurePursuit

# mini_akm joints and STL bounds in metres. The custom shell is hand measured.
# The front track includes the lateral distance from kingpin to wheel centre.
MODEL = dict(wheelbase=0.14325, front_track=0.16425, rear_track=0.15953,
             front_outer_width=0.18940, rear_outer_width=0.18467,
             wheel_diameter=0.06636, tire_width=0.02604, kingpin_half_track=0.052,
             rear_axle_to_base_link=0.069657, base_to_laser=0.05134,
             body_length=0.32, body_width=0.18, rear_axle_to_front=0.25,
             rear_axle_to_rear=0.07, joint_limit=0.39)


def trajectory(plan, path, graph, options, bends, *, min_radius=None):
    """Nominal controller, 20 Hz rear-axle integration. Only the lab varies radius."""
    if not isinstance(options, dict) or options.get("vehicle_id") not in ("wheeltec-01", "wheeltec-02"):
        raise ValueError("请选择预览车辆")
    vid = options["vehicle_id"]
    edits = plan.get("edits") or {}
    edited_edges = set((edits.get("edges") or {}).keys())
    edited_nodes = {int(k) for k in (edits.get("nodes") or {}) if str(k).isdigit()}
    early = (graph.nodes[123]["pose"]
             if "123:271" not in edited_edges and 123 not in edited_nodes
             and vid == "wheeltec-02" and tuple(plan["nodes"][:3]) == (1, 123, 271) else None)
    kwargs = {} if min_radius is None else {"min_turning_r_m": min_radius}
    tracker = AckermannPurePursuit(path, closed=plan["closed"], early_turn_xy=early, **kwargs)
    result = dict(model=MODEL, vehicle_id=vid, min_radius=tracker.min_turning_r_m,
                  cruise_speed=tracker.v_cruise_mps, turn_speed=tracker.v_turn_mps,
                  approach_speed=tracker.v_approach_mps,
                  samples=path, bend_revision=bends.get("revision"),
                  prediction=[], anchors=[], status="reference")
    eligible_sections = []
    if bends:
        for sec in bends["sections"]:
            via = sec.get("via") or ()
            sec_edges = {f"{u}:{v}" for u, v in zip(via, via[1:])}
            if sec.get("anchor") in edited_nodes or (sec_edges & edited_edges):
                continue
            eligible_sections.append(sec)
        ids = tuple(plan["nodes"])
        seq = ids[:-1] * 2 if plan["closed"] else ids
        result["bend_available"] = any(
            len(via) <= len(ids) and any(seq[i:i+len(via)] == via for i in range(len(ids)-1))
            for via in (tuple(s["via"]) for s in eligible_sections))
    if options.get("predict") is not True:
        return result
    # graph.plan already produced a sampled path. Load restrictions stay on the plan.
    if eligible_sections and options.get("bend_assist") is True:
        tracker.enable_bends(graph.nodes, plan["nodes"], eligible_sections, vehicle_id=vid)
        result["anchors"] = tracker.bend_anchors
    x, y, yaw = path[0]
    rear_offset = MODEL["rear_axle_to_base_link"]
    dt = 0.05
    # Retain samples roughly every centimetre and at every change in path index.
    # A bad path must not keep an HTTP preview running forever.
    log = result["prediction"]
    limit = min(12000, int(2 * plan["length_m"] / (tracker.v_approach_mps * dt)) + 100)
    result["status"] = "incomplete"
    k = 0.0
    for step in range(limit):
        cmd = tracker.step(x, y, yaw, dt_s=dt)
        if tracker.laps or cmd["status"] != "TRACKING":
            result["status"] = "complete" if tracker.laps else cmd["status"]
            if cmd["status"] == "GOAL_REACHED":
                # This is the zero-command pose, not a measured standstill.
                result["goal_trigger"] = dict(x=x, y=y, yaw=yaw, k=k)
            elif not tracker.laps:
                result["stop"] = {key: cmd[key] for key in ("nearest_idx", "cte_m", "heading_err_deg")
                                  if key in cmd}
            break
        if not plan["closed"] and "goal_approach" not in result and math.dist((x, y), path[-1][:2]) <= 0.20:
            result["goal_approach"] = dict(x=x, y=y, yaw=yaw)
        speed = cmd["vx"]
        k = max(-1/tracker.min_turning_r_m, min(1/tracker.min_turning_r_m, cmd["wz"] / speed))
        if step % 2 == 0 or tracker.nearest_idx != log[-1][0]:
            lateral = tracker.lateral_error(x,y) or 0.
            log.append([tracker.nearest_idx, round(x,6), round(y,6), round(yaw,6), round(k,6), round(lateral,6)])
        # Integrate a circular arc at the rear axle, then return to the TF origin.
        half = speed * k * dt / 2
        ds = speed * dt * (math.sin(half) / half if half else 1.)
        x += ds * math.cos(yaw+half) + rear_offset * (math.cos(yaw+2*half) - math.cos(yaw))
        y += ds * math.sin(yaw+half) + rear_offset * (math.sin(yaw+2*half) - math.sin(yaw))
        yaw += 2 * half
    else:
        result["stop"] = dict(nearest_idx=tracker.nearest_idx)
    return result
