"""Run the isolated, loopback-only extension editor. No vehicle APIs or file writes."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from urllib.parse import urlsplit

from adapter.map_loader import SandtableMapStore, PROJECT_ROOT, MAP_DIR, _parse_p5_pgm
from adapter.trajectory_preview import trajectory, MODEL
from lab.exit_paths import candidates
from lab.planner import Overlay

HERE = Path(__file__).resolve().parent
ASSETS = {"/"+name: HERE/"lab"/name for name in
          ("index.html", "style.css", "app.js", "canvas.js", "fit.js", "demo.json", "demo.js",
           "parking.js", "lot.js", "parking.css", "clearance.js", "records.js", "records.css")}
ASSETS["/"] = ASSETS["/index.html"]
for name in ("vehicle_overlay.js", "ackermann.js", "route_geometry.js", "small_loop_history.json",
             "teaching_format.js"):
    ASSETS["/"+name] = HERE/"web"/name


def parking_grid(store):
    # Preserve the planner's >210 test, and retain each reason independently.
    layers = [_parse_p5_pgm((MAP_DIR/'original'/name).read_bytes())
              for name in ('map.pgm', 'roads.pgm', 'keepout.pgm')]
    m = store.bundle['map_meta']
    w,h = m['width_px'],m['height_px']
    if any(layer[:2] != (w,h) for layer in layers):
        raise ValueError('栅格尺寸不一致')
    cells = [(1 if a<60 else 2 if a<=210 else 0) | (4 if b<=210 else 0) | (8 if c<=210 else 0)
             for a,b,c in zip(*(layer[2] for layer in layers))]
    return dict(width=w,height=h,resolution=m['resolution_m'],model=MODEL,
                origin=[m['origin_x_m'],m['origin_y_m']],cells=cells)


def reference(store, key, vehicle):
    if key not in ('A','B','C'):
        raise ValueError('请选择小圈 A、B 或 C')
    preset = store.bundle['presets'][0]
    if key in ('B','C'):
        suffix = '几何' if key == 'B' else '跟踪'
        path = PROJECT_ROOT/'routes/small_loop_20261226'/f'WHEELTEC-小圈-{suffix}优化-V1.json'
        data = json.loads(path.read_text(encoding='utf-8'))
        meta = store.bundle['map_meta']
        if (data.get('kind') != 'route' or data.get('format') != 1 or data.get('frame') != meta['frame_id']
                or any(data.get(k) != meta[k] for k in ('map_version','network_id','network_sha256'))
                or data['route'].get('scope') not in ('shared',vehicle)):
            raise ValueError('候选路线与当前路网不匹配')
        preset = data['route']
    plan = store.graph.plan(preset['nodes'], edits=preset['edits'], with_path=True)
    return trajectory(plan,plan.pop('path'),store.graph,dict(vehicle_id=vehicle,predict=True),{})


class Handler(BaseHTTPRequestHandler):
    def reply(self, data, kind='application/json', code=200):
        if not isinstance(data,bytes):
            data = json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type',kind)
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Security-Policy',"default-src 'self'; img-src 'self' data:; object-src 'none'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/map':
            return self.reply(self.server.store.bundle)
        if path == '/grid':
            return self.reply(self.server.grid)
        if path in ('/map.png','/roads.png','/keepout.png'):
            return self.reply(self.server.store.get_layer_png(path[1:-4]),'image/png')
        if path in ASSETS:
            asset = ASSETS[path]
            kind = {'.js':'text/javascript','.html':'text/html; charset=utf-8',
                    '.css':'text/css','.json':'application/json'}[asset.suffix]
            return self.reply(asset.read_bytes(),kind)
        self.send_error(404)

    def do_POST(self):
        if self.path not in ('/preview','/check','/suggest','/reference','/exits'):
            return self.send_error(404)
        try:
            size = int(self.headers.get('Content-Length',0))
            if not 0 < size <= 2_000_000 or self.headers.get_content_type() != 'application/json':
                return self.send_error(400)
            req = json.loads(self.rfile.read(size))
            store = self.server.store
            if self.path == '/exits':
                return self.reply(candidates(store,req))
            if self.path == '/reference':
                return self.reply(reference(store,req['key'],req['vehicle']))
            overlay = Overlay(store, req['layer'])
            if self.path == '/check':
                return self.reply({'ok':True})
            self.reply(overlay.suggest(req) if self.path == '/suggest' else overlay.preview(req))
        except (KeyError, TypeError, IndexError, AttributeError, ArithmeticError, RecursionError):
            self.reply({'error':'请检查扩展路网字段、节点编号和道路几何'},code=400)
        except ValueError as exc:
            self.reply({'error':str(exc)},code=400)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8783)
    args = parser.parse_args()
    with ThreadingHTTPServer(('127.0.0.1',args.port),Handler) as server:
        server.store = SandtableMapStore()
        server.grid = parking_grid(server.store)
        print(f'扩展路网 · 仅离线 http://127.0.0.1:{server.server_port}/',flush=True)
        server.serve_forever()
