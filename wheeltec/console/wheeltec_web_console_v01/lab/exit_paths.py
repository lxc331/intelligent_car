"""Forward-only parking candidates. No ROS, command endpoints or shared-map writes.

A fillet tangent to two rays is chosen in map metres. Subdivide it into quadratic
Bezier arcs for exactly the same editable extension format as the route lab.
The declared radius is a what-if limit on *rear axle* curvature, not a measurement.
"""
from __future__ import annotations

import math

from adapter.trajectory_preview import MODEL, trajectory
from lab.planner import Overlay, angle, mix, point, require, split
from road_planner import curve_radius
from route_controller import dense_path, finite, wrap_angle

OFFSET = MODEL['rear_axle_to_base_link']
RADII = (.30, .40, .45, .50)


def forward(p, yaw, distance):
    return [p[0]+distance*math.cos(yaw), p[1]+distance*math.sin(yaw)]


def along(p, origin, yaw):
    return (p[0]-origin[0])*math.cos(yaw) + (p[1]-origin[1])*math.sin(yaw)


def heading(a, b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


def stations(store, link):
    """Only interior anchors, with space for the editor's 2 cm split minimum."""
    u, v = link
    g = store.graph
    a, b = g.nodes[u]['pose'], g.nodes[v]['pose']
    ctrl = g.nodes[u].get('curve_to', {}).get(v)
    count = max(10, math.ceil(g.edges[link]['length_m']/.01))
    for i in range(1, count):
        t = i/count
        left, p, right = split(a, ctrl, b, t)
        if min(math.dist(a,p),math.dist(b,p)) >= .021:
            yield t, p, heading(left or a, right or b)


def fillets(start, yaw, choices, rear_radius):
    """Intersect initial ray and road tangent. Back up by R*tan(theta/2)."""
    for t, q, final in choices:
        change = wrap_angle(final-yaw)
        if not math.radians(8) <= abs(change) <= math.radians(145):
            continue
        # q-start = before * unit(yaw) + after * unit(final).
        before = along(q,start,final-math.pi/2)/math.sin(change)
        after = along(q,start,yaw+math.pi/2)/math.sin(change)
        n = math.ceil(abs(change)/math.radians(18))
        half_step = change/(2*n)
        # Min radius of one tangent quadratic is circle R * cos(half_step).
        desired = math.hypot(rear_radius,OFFSET)/math.cos(half_step)
        tau = math.tan(abs(change)/2)
        maximum = min(before,after)/tau
        if maximum <= .15:
            continue
        r = min(desired,maximum)
        lead, runout = before-r*tau, after-r*tau
        # Never snap the tangent points; allow only real straight segments.
        if any(1e-7 < x < .02001 for x in (lead,runout)):
            continue
        p = forward(start,yaw,lead)
        parts = [dict(ctrl=None,via=p)] if lead > .02 else []
        arm = r*math.tan(abs(half_step))
        for j in range(n):
            c = forward(p,yaw+j*2*half_step,arm)
            p = forward(c,yaw+(j+1)*2*half_step,arm)
            parts.append(dict(ctrl=c,via=p))
        if runout > .02:
            parts.append(dict(ctrl=None))
        else:
            parts[-1].pop('via')
        # Prefer reaching the intended radius over joining a few cm earlier.
        cost = 50*(desired-r)+runout+lead*.02
        yield cost, lead, (t,q,final), parts


def transitions(start, yaw, choices, rear_radius, lead):
    """A tangent quadratic pair also handles nearly parallel/splayed lanes."""
    p = forward(start,yaw,lead)
    for t,q,final in choices:
        span = math.dist(p,q)
        if span < .12 or min(along(q,p,yaw),along(q,p,final)) < .04:
            continue
        for f in (.32,.42,.25):
            a, b = forward(p,yaw,f*span), forward(q,final,-f*span)
            mid = mix(a,b,.5)
            if min(math.dist(p,mid),math.dist(mid,q)) <= .025:
                continue
            radii = [curve_radius(p,a,mid),curve_radius(mid,b,q)]
            r = min(v or math.inf for v in radii)
            if r < .15:
                continue
            parts = [dict(ctrl=None,via=p)] if lead else []
            parts.extend([dict(ctrl=a,via=mid),dict(ctrl=b)])
            yield 50*max(0.,math.hypot(rear_radius,OFFSET)-r)+span,lead,(t,q,final),parts


def layer_for(store, req, name, start, anchor, parts):
    t, q, final = anchor
    m = store.bundle['map_meta']
    bay = req['bay']
    return dict(kind='extension', format=1, frame='map', simulated=True,
                network_id=m['network_id'], network_sha256=m['network_sha256'],
                map_version=m['map_version'], name=f'出库研究 · 车位 {bay} · {name}',
                nodes=[dict(id='U1', name=f'车位 {bay}', type='parking', xy=start,
                            yaw=wrap_angle(req['start'][2])),
                       dict(id='U2', name='汇入点', type='anchor', xy=q, yaw=final,
                            anchor=[*req['merge'],t])],
                edges=[dict(u='U1', v='U2', width=.4, parts=parts,
                            source=dict(vehicle=req['vehicle'], bay=bay, simulated=True))],
                start='U1', end=req['end'], toward=req.get('toward'),
                sensitivity_radius_m=req['radius'])


def ideal(path, yaw):
    """No-slip rear heading along reference chords, not the tangent at base_link."""
    frames = []
    for i,(x,y,tangent) in enumerate(path):
        diff = wrap_angle(tangent-yaw)
        frames.append([x,y,yaw,math.tan(diff)/OFFSET])
        if i+1 < len(path):
            ds = math.dist((x,y),path[i+1][:2])
            yaw = tangent-2*math.atan(math.tan(diff/2)*math.exp(-ds/OFFSET))
    return frames


def evaluate(store, req, layer, name, offset, lead):
    overlay = Overlay(store,layer)
    ids = overlay.route('U1',req['end'],req.get('toward'))
    g = overlay.graph
    path, warnings, radii = [], [], []
    turns = []
    for u,v in zip(ids,ids[1:]):
        e = g.edges[u,v]
        segment = overlay.custom.get((u,v)) or dense_path(g.nodes,(u,v))
        if path:
            turns.append(angle(path[-1][2],segment[0][2]))
            path.pop()
        path.extend(segment)
        turns.append(e.get('join',0.))
        if e['radius_m'] is not None:
            radii.append(e['radius_m'])
        if v > 0 and e['blocked']:
            warnings.append(f'公共段 {overlay.keys[u]} → {v} 存在通行限制')
    merge_i = len(overlay.custom[ids[0],ids[1]])-1
    q = layer['nodes'][1]
    merge = [*q['xy'],q['yaw']]
    gate = req['gate']
    gi = next((i for i,p in enumerate(path[:merge_i+1]) if along(p,gate,gate[2]) >= 0),None)
    require(gi is not None and gi > 0, '参考线未从内向外穿过出口，请检查闸口坐标和朝向')
    gate_offset = along(path[gi],gate,gate[2]+math.pi/2)
    total = sum(math.dist(p[:2],q[:2]) for p,q in zip(path,path[1:]))
    yaw = layer['nodes'][0]['yaw']
    path[0] = (*path[0][:2],yaw)
    plan = dict(length_m=total,nodes=ids,closed=False,edits={'extension':True})
    result = trajectory(plan,path,g,dict(vehicle_id=req['vehicle'],predict=True),{},
                        min_radius=req['radius'])
    result['ideal'] = ideal(path,yaw)
    log = result['prediction']
    nearest = min(log,key=lambda p:abs(p[0]-merge_i),default=None)
    merge_error = (angle(nearest[3],merge[2]) if nearest and log[-1][0]>=merge_i-1 else None)
    goal = result.get('goal_trigger')
    desired = (store.graph.edges[req['end'],req['toward']]['start_yaw']
               if req.get('toward') is not None else path[-1][2])
    target_error = angle(goal['yaw'],desired) if goal else None
    exit_radius = g.edges[ids[0],ids[1]]['radius_m']
    minimum = min(radii,default=None)
    if exit_radius is not None and exit_radius+.0001 < math.hypot(req['radius'],OFFSET):
        warnings.append('出库半径不足，仅作超限对照')
    if minimum is not None and minimum < req['radius']-1e-6:
        warnings.append('全程最小半径低于假设值')
    if max(turns) > 10:
        warnings.append(f'路线采样接缝达 {max(turns):.1f}°')
    if result['status'] != 'GOAL_REACHED' or not log:
        warnings.append('预测未走完接入段')
    if merge_error is not None and merge_error > 15:
        warnings.append(f'预测汇入航向偏差 {merge_error:.1f}°')
    if target_error is not None and target_error > 15:
        warnings.append(f'预测抵达方向与后续方向相差 {target_error:.1f}°')
    if total > 2.5*max(.5,math.dist(path[0][:2],path[-1][:2])):
        warnings.append('接入绕行较长，请核对方向')
    return dict(name=name, startOffset=offset, turn=lead, merge=merge, mergeIndex=merge_i,
                mergeError=math.dist(nearest[1:3],merge[:2]) if merge_error is not None else None,
                gateIndex=gi, gateOffset=gate_offset, length=total, radius=minimum,
                exitRadius=exit_radius, jump=max(turns), headingError=merge_error,
                targetError=target_error, maxLateral=max((abs(p[5]) for p in log),default=None),
                ids=ids[2:], warnings=warnings, trajectory=result, layer=layer)


def candidates(store, req):
    """Three alternative forward fillets, not a collision-free guarantee."""
    for k in ('start','gate'):
        p = req[k]
        require(isinstance(p,list) and len(p)==3 and all(map(finite,p)), '缺少车辆或闸口位姿')
        point(p[:2])
    require(req['bay'] in ('1','2') and req['vehicle'] in ('wheeltec-01','wheeltec-02'),
            '车位或车辆无效')
    radius,link,end = req['radius'],tuple(req['merge']),req['end']
    require(radius in RADII, '请选择 30 / 40 / 45 / 50 cm 假设半径')
    require(len(link)==2 and all(type(i) is int for i in (*link,end)) and link in store.graph.edges
            and end in store.graph.nodes, '无效的汇入道路或巡航起点')
    require(req.get('toward') is None or (end,req['toward']) in store.graph.edges,
            '后续方向不是目标点的有向出口')
    pose, gate = req['start'],req['gate']
    yaw = wrap_angle(pose[2])
    if angle(yaw,gate[2]) > 75 or along(pose,gate,gate[2]) >= 0:
        return dict(items=[],notes=['起点位于闸外或车头未朝向出口，不能按纯前进出库'])
    choices = list(stations(store,link))
    if req.get('station') is not None:
        t = req['station']
        require(finite(t) and 0 < t < 1, '汇入比例须在 0 和 100% 之间')
        a,b = [store.graph.nodes[i]['pose'] for i in link]
        left,p,right = split(a,store.graph.nodes[link[0]].get('curve_to',{}).get(link[1]),b,t)
        require(min(math.dist(p,a),math.dist(p,b)) >= .02, '汇入点离道路端点不足 2 cm')
        choices = [(t,p,heading(left or a,right or b))]
    items, notes = [], []
    for name, offset, extra in [('早转 · 宽弧',.03,.12),('中转 · 均衡',0.,.06),('晚转 · 紧弧',-.03,0.)]:
        if not req.get('varyStart'):
            offset = 0.
        start = forward(pose,yaw,offset)
        rows = list(fillets(start,yaw,choices,radius+extra))
        if not rows:
            depth = along(gate,start,yaw)
            lead = max(.025,depth+(.5*radius-.16)-extra)
            rows = list(transitions(start,yaw,choices,radius+extra,lead))
        if not rows:
            notes.append(f'{name}：前进空间或下游切入长度不足，请检查朝向或改选下游道路')
            continue
        _,lead,anchor,parts = min(rows,key=lambda row:row[0])
        if any(abs(item['turn']-lead)<.015 and math.dist(item['merge'][:2],anchor[1])<.025
               and item['startOffset']==offset for item in items):
            notes.append(f'{name}：可用空间有限，已合并近似重复路线')
            continue
        layer = layer_for(store,req,name,start,anchor,parts)
        try:
            items.append(evaluate(store,req,layer,name,offset,lead))
        except ValueError as exc:
            notes.append(f'{name}：{exc}')
    return dict(items=items,notes=notes)
