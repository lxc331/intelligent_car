"""Temporary, directed overlays for offline previews. Never mutate the public graph."""
from copy import copy
import math
import re

from adapter.trajectory_preview import trajectory
from road_planner import MAX_JOIN_DEG, TURN_RADIUS, curve_radius
from route_controller import dense_path, finite, wrap_angle


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def point(p):
    require(isinstance(p, list) and len(p) == 2 and all(finite(x) for x in p)
            and -5.04 <= p[0] < 8.26 and -7.53 <= p[1] < 5.97, '坐标超出 map 范围')
    return p


def mix(a, b, t):
    return [x + (y-x)*t for x, y in zip(a, b)]


def split(a, c, b, t):
    if c is None:
        return None, mix(a, b, t), None
    left, right = mix(a, c, t), mix(c, b, t)
    return left, mix(left, right, t), right


def angle(a, b):
    return abs(math.degrees(wrap_angle(a-b)))


class Overlay:
    def __init__(self, store, data):
        self.store = store
        m = store.bundle['map_meta']
        require(data.get('kind') == 'extension' and data.get('format') == 1
                and data.get('frame') == 'map' and all(data.get(k) == m[k] for k in
                ('network_id', 'network_sha256', 'map_version')), '文件类型、坐标系或公共路网版本不符')
        nodes, edges = data['nodes'], data['edges']
        require(isinstance(nodes, list) and len(nodes) <= 256 and isinstance(edges, list)
                and len(edges) <= 512, '扩展层最多 256 节点、512 条道路')
        g = self.graph = copy(store.graph)
        g.nodes = {i: dict(n, to=list(n['to'])) for i, n in g.nodes.items()}
        g.edges = g.edges.copy()
        self.ids = {u: u for u in g.nodes}
        self.yaw, self.custom, anchors = {}, {}, {}
        for i, n in enumerate(nodes, 1):
            key = n['id']
            require(isinstance(key, str) and re.fullmatch('U[1-9][0-9]{0,7}', key)
                    and key not in self.ids, '扩展节点编号无效或重复')
            require(isinstance(n['name'], str) and 0 < len(n['name'].strip()) <= 48
                    and n['type'] in ('parking', 'normal', 'merge', 'gate', 'anchor')
                    and finite(n['yaw']) and abs(n['yaw']) <= math.pi + 1e-6, '节点名称、类型或朝向无效')
            self.ids[key] = -i
            self.yaw[-i] = n['yaw']
            g.nodes[-i] = dict(pose=point(n['xy']), to=[])
            if n['type'] == 'anchor':
                u, v, t = n['anchor']
                require((u, v) in store.graph.edges and finite(t) and 0 < t < 1, '虚拟点不在公共道路上')
                anchors.setdefault((u, v), []).append((t, -i))
        self.keys = {v: k for k, v in self.ids.items()}
        # Split only the directed copy, exactly preserving each quadratic.
        for (u, v), positions in anchors.items():
            a, b = g.nodes[u]['pose'], g.nodes[v]['pose']
            c = g.nodes[u].get('curve_to', {}).get(v)
            original = g.edges.pop((u, v))
            g.nodes[u]['to'].remove(v)
            prev = 0
            for t, w in sorted(positions) + [(1., v)]:
                left, mid, c = split(a, c, b, (t-prev)/(1-prev))
                require(math.dist(mid, g.nodes[w]['pose']) < 1e-6, '虚拟点坐标与公共道路不符')
                self.add(u, w, [dict(ctrl=left)], original['width_m'], original)
                u, a, prev = w, mid, t
        require(sum(len(e['parts']) for e in edges) <= 1600, '请将过长路网分区保存')
        for e in edges:
            u, v = self.id(e['u']), self.id(e['v'])
            require((self.keys[u], self.keys[v]) not in anchors, '不可替换公共道路')
            self.add(u, v, e['parts'], e['width'])

    def id(self, key):
        require(type(key) in (int, str) and key in self.ids, '节点不存在')
        return self.ids[key]

    def add(self, u, v, parts, width, original=None):
        g = self.graph
        require(u != v and (u, v) not in g.edges, '道路重复或首尾相同')
        require(isinstance(parts, list) and 1 <= len(parts) <= 256 and finite(width)
                and (original or .1 <= width <= 3), '路段数量或宽度无效')
        a = g.nodes[u]['pose']
        path, radii, joins = [], [], []
        for j, part in enumerate(parts):
            last = j == len(parts)-1
            require(set(part) == ({'ctrl'} if last else {'ctrl', 'via'}), '经过点格式有误')
            b = g.nodes[v]['pose'] if last else point(part['via'])
            c = None if part['ctrl'] is None else point(part['ctrl'])
            require(math.dist(a, b) >= .01999, '相邻点须至少相距 2 cm')
            if c:
                require(all(sum((z-x)*(y-x) for x,y,z in zip(p,q,c)) > 0
                            for p,q in ((a,b),(b,a))), '控制点导致折返，请移回两端之间')
            r = curve_radius(a, c, b)
            if r is not None:
                radii.append(r)
            seg = dense_path({0:dict(pose=a, to=[1], curve_to={1:c}), 1:dict(pose=b)}, [0,1])
            if path:
                joins.append(angle(path[-1][2], seg[0][2]))
                path.pop()
            path.extend(seg)
            a = b
        r, jump = min(radii, default=None), max(joins, default=0)
        clear = all(g._free(x,y) for x,y,_ in path)
        blocked = original['blocked'] if original else (
            width <= .19 or (r is not None and r < TURN_RADIUS) or jump > MAX_JOIN_DEG)
        g.edges[u,v] = dict(length_m=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:])),
            start_yaw=path[0][2], end_yaw=path[-1][2], radius_m=r, width_m=width,
            center_clear=clear, blocked=blocked, join=jump)
        g.nodes[u]['to'].append(v)
        self.custom[u,v] = path

    def route(self, start, end, toward=None, direct=False):
        u, v = self.id(start), self.id(end)
        g = self.graph
        require(u != v, '请选择不同的起终点')
        if direct:
            require((u,v) in self.custom, '请选择一条扩展道路')
            return [u,v]
        # Sentinel edges let RoadNetwork._join count start and arrival heading
        # risk too, and avoid its direct-edge shortcut. No changes to public data.
        yaw = self.yaw.get(u)
        arrival = self.yaw.get(v)
        if toward is not None:
            require((v,toward) in self.store.graph.edges, '巡航方向不是起点的公共出口')
            arrival = self.store.graph.edges[v,toward]['start_yaw']
        prefix = [u]
        if yaw is not None:
            g.edges[-1001,u] = dict(end_yaw=yaw)
            prefix.insert(0,-1001)
        dest = v
        if arrival is not None:
            dest = -1002
            g.nodes[v]['to'].append(dest)
            g.edges[v,dest] = dict(length_m=0, blocked=False, start_yaw=arrival)
        try:
            path = list(g._join(prefix, dest))
        except ValueError:
            raise ValueError(f'{start} → {end} 无有向路径，请连接出口或调整方向') from None
        finally:
            if dest != v:
                g.nodes[v]['to'].remove(dest)
                del g.edges[v,dest]
            g.edges.pop((-1001,u), None)
        return path if dest == v else path[:-1]

    def preview(self, req):
        g = self.graph
        toward = req.get('toward')
        route = self.route(req['start'],req['end'],toward,req.get('direct',False))
        path, warnings, radii, widths = [], [], [], []
        max_jump = 0
        for u,v in zip(route, route[1:]):
            e = g.edges[u,v]
            seg = self.custom.get((u,v)) or dense_path(g.nodes, (u,v))
            if path:
                max_jump = max(max_jump, angle(path[-1][2], seg[0][2]))
                path.pop()
            path.extend(seg)
            max_jump = max(max_jump, e.get('join',0))
            if e['radius_m'] is not None:
                radii.append(e['radius_m'])
            widths.append(e['width_m'])
            if not e['center_clear']:
                warnings.append('超出公共可行栅格或进入禁区，需测量核实')
            if e['blocked']:
                warnings.append(f'{self.keys[u]} → {self.keys[v]} 存在几何或通行限制')
        require(len(path) <= 5000, '路线过长，请拆分')
        length = sum(g.edges[a,b]['length_m'] for a,b in zip(route,route[1:]))
        gap = math.dist(path[0][:2],path[-1][:2])
        closed = length > 1 and gap <= .1 and angle(path[0][2],path[-1][2]) <= 30
        if not closed and length > 2.5*max(.5,gap):
            warnings.append('绕行较长，请核对道路方向')
        start = self.yaw.get(route[0],path[0][2])
        end = (self.store.graph.edges[route[-1],toward]['start_yaw'] if toward is not None
               else self.yaw.get(route[-1],path[-1][2]))
        delta = angle(start,path[0][2]), angle(end,path[-1][2])
        if max(delta) > 15:
            warnings.append('起点或到达航向不连续')
        if max_jump > 10:
            warnings.append(f'接缝最大转角 {max_jump:.1f}°，请调整控制点')
        if radii and min(radii) < TURN_RADIUS:
            warnings.append('参考半径小于 30 cm')
        if min(widths) < .3:
            warnings.append('标宽不足 30 cm')
        path[0] = (*path[0][:2],start)
        ids = [self.keys[k] for k in route]
        plan = dict(nodes=ids, edits={'extension': True}, closed=closed, length_m=length)
        prediction_path = path
        if closed:
            # An open tracker would immediately report GOAL_REACHED near the start.
            # Ease only the forecast copy onto its first point over the last 50 cm.
            warnings.append(f'首尾相距 {gap*100:.1f} cm，仅预测副本按单圈衔接')
            prediction_path = path.copy()
            prediction_path[-1] = path[0]
            d = 0.
            for i in range(len(path)-2, 0, -1):
                d += math.dist(path[i][:2], path[i+1][:2])
                if d >= .5:
                    break
                t = d/.5
                w = 1 - t*t*(3-2*t)
                x,y = [path[i][j] + w*(path[0][j]-path[-1][j]) for j in (0,1)]
                nx,ny,_ = prediction_path[i+1]
                prediction_path[i] = (x,y,math.atan2(ny-y,nx-x))
        result = trajectory(plan,prediction_path,g,dict(vehicle_id=req['vehicle'],predict=True),{})
        result['samples'] = path
        if result['status'] == 'GOAL_REACHED' and not result['prediction']:
            warnings.append('起点已在到站容差内，没有行驶预测')
        return dict(ids=ids,length=length,radius=min(radii,default=None),width=min(widths),
                    jump=max_jump,delta=delta,warnings=list(dict.fromkeys(warnings)),trajectory=result)

    def suggest(self, req):
        """Rank forward-only connectors to public entries with a path to the goal."""
        u, v = self.id(req['start']), self.id(req['end'])
        require(u < 0 and v > 0, '请选扩展出口和公共目标')
        g = self.graph
        a, yaw = g.nodes[u]['pose'], self.yaw[u]
        candidates = []
        # A teaching pass can finish on the interior of a road. Try a directed
        # projection, not a new line that silently bypasses the next junction.
        for (p,q), edge in self.store.graph.edges.items():
            if edge['blocked'] or (p,q) not in g.edges:
                continue
            left, right = g.nodes[p]['pose'], g.nodes[q]['pose']
            c = g.nodes[p].get('curve_to', {}).get(q)
            count = max(2, math.ceil(edge['length_m']/.01))
            _, t, mid = min((math.dist(a,xy),i/count,xy) for i in range(1,count)
                            for xy in [split(left,c,right,i/count)[1]])
            d = math.dist(a, mid)
            if d > .08 or min(math.dist(x,mid) for x in (left,right)) < .09:
                continue
            first, _, _ = split(left,c,right,t)
            x,y = first or left
            bearing = math.atan2(mid[1]-y,mid[0]-x)
            if angle(bearing,yaw) > 30:
                continue
            try:
                tail = [q] if q == v else list(self.store.graph._join([p,q],v))
            except ValueError:
                continue
            links = list(zip([p]+tail,tail))
            graph = self.store.graph
            if any(graph.edges[k]['blocked'] for k in links):
                continue
            jumps = [graph._turn(i,j) for i,j in zip(links,links[1:])]
            if req.get('toward') is not None:
                jumps.append(graph._turn(links[-1],(v,req['toward'])))
            if max(jumps,default=0) > MAX_JOIN_DEG:
                continue
            length = sum(graph.edges[k]['length_m'] for k in links)-t*edge['length_m']
            candidates.append(dict(anchor=[p,q,t],xy=mid,yaw=bearing,parts=[],tail=tail,
                                   length=length,cost=length+d))
        for w, n in self.store.graph.nodes.items():
            b = n['pose']
            d = math.dist(a,b)
            if d > 2 or (u,w) in g.edges:
                continue
            direction = math.atan2(b[1]-a[1],b[0]-a[0])
            if d > .08 and angle(direction,yaw) > 80:
                continue
            try:
                tail = [w] if w == v else list(self.store.graph._join([w],v))
            except ValueError:
                continue
            links = list(zip(tail,tail[1:]))
            if any(self.store.graph.edges[p]['blocked'] for p in links):
                continue
            joins = [self.store.graph._turn(x,y) for x,y in zip(links,links[1:])]
            towards = req.get('toward')
            goal = self.store.graph.edges[v,towards]['start_yaw'] if towards is not None else None
            if links and goal is not None:
                joins.append(angle(self.store.graph.edges[links[-1]]['end_yaw'],goal))
            if max(joins,default=0) > MAX_JOIN_DEG:
                continue
            arrive = self.store.graph.edges[links[0]]['start_yaw'] if links else (
                goal if goal is not None else direction)
            if d <= .08:
                if angle(arrive,yaw) > 30:
                    continue
                parts = []
            else:
                if angle(arrive,direction) > 80:
                    continue
                for f in (.33,.42,.25,.49):
                    left = [a[0]+d*f*math.cos(yaw),a[1]+d*f*math.sin(yaw)]
                    right = [b[0]-d*f*math.cos(arrive),b[1]-d*f*math.sin(arrive)]
                    parts = [dict(ctrl=left,via=mix(left,right,.5)),dict(ctrl=right)]
                    try:
                        self.add(u,w,parts,.4)
                    except ValueError:
                        continue
                    e = g.edges.pop((u,w))
                    del self.custom[u,w]
                    g.nodes[u]['to'].remove(w)
                    if not e['blocked']:
                        d = e['length_m']
                        break
                else:
                    continue
            length = sum(self.store.graph.edges[p]['length_m'] for p in links)
            candidates.append(dict(v=w,parts=parts,tail=tail,length=d+length,
                cost=d*1.5+length+angle(yaw,arrive)/180))
        require(candidates, '2 m 内无合适的同向接入，请增加过渡点或调整出口朝向')
        return sorted(candidates,key=lambda item:item['cost'])[:4]
