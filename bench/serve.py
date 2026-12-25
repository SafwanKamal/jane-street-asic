"""Loopback-only GUI for the AGG14 instrument. No serial/JTAG backend."""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import threading

from runner import CLOCK, STORE, digest, execute, inventory, job, now
from check_capture import check
from sensor_feed import view as sensor_view

UI = Path(__file__).with_name('ui')
STATIC = {'/sensors.js':('sensors.js','text/javascript'), '/':('index.html','text/html'), '/app.js':('app.js','text/javascript'), '/style.css':('style.css','text/css')}


class Instrument:
    def __init__(self):
        self.lock = threading.Lock()
        self.active = None
        self.source = digest()
        self.cases = inventory()
        self.runs = deque(maxlen=50)
        self.logs = deque(maxlen=100)
        self.seen = set()
        self.refresh()
        self.log('RTL runner ready · physical interfaces disabled')

    def refresh(self):
        # Include CLI runs as soon as their result is atomically published.
        for path in sorted(STORE.glob('*/result.json'),key=lambda p:p.stat().st_mtime):
            key = path.parent.name
            if key in self.seen or (self.active and key==self.active['id']):
                continue
            if not re.fullmatch('[a-f0-9]{32}',key):
                continue
            try:
                data = json.loads(path.read_text(encoding='utf8'))
            except (ValueError,OSError):
                continue
            if data.get('id')==key and data.get('status') in ('passed','failed'):
                self.seen.add(key)
                self.runs.appendleft(data)
                self.log(f"{data['case_id']} · {data['status']} · imported local record")

    def replay_source(self):
        return next((r for r in self.runs if r['status']=='passed' and r['mode']=='rtl'
                     and r['source_hash']==self.source and (STORE/r['id']/'capture.json').is_file()),None)

    def options(self):
        saved = self.replay_source()
        audit = dict(id='audit',name='Integrity audit',mode='replay',group='Capture validation',
                     available=bool(saved),expected_bytes=None,reason='' if saved else 'Needs a passing run from this source',
                     description='Re-score the newest matching RTL capture and test twelve damaged copies. Metrics describe the original simulation, not a new transfer.')
        return self.cases + [audit]

    def log(self, message):
        self.logs.append(f'{now()[11:19]} UTC  {message}')

    def state(self):
        with self.lock:
            self.refresh()
            return dict(version=1,clock_hz=CLOCK,revision='agg14',source_hash=self.source,hardware='disconnected',
                        cases=self.options(),active=self.active,runs=list(self.runs),logs=list(self.logs))

    def submit(self, key):
        with self.lock:
            if not any(c['available'] and c['mode'] in ('rtl','replay') and c['id']==key for c in self.options()):
                return 400, {'error':'Unknown or unavailable case'}
            if self.active:
                return 409, {'error':'Another run is active'}
            if self.source!=digest():
                return 409, {'error':'Sources changed; restart the runner'}
            saved = self.replay_source() if key=='audit' else None
            self.active = job(saved['case_id'] if saved else key)
            self.active['case_id'] = key
            self.log('Checking saved capture and mutations' if saved else f'{key} · compiling and simulating isolated inputs')
            threading.Thread(target=self.finish,args=(self.active,saved)).start()
            return 202, self.active

    def replay(self, active, saved):
        names = check(STORE/saved['id'])
        result = {**saved, **active, 'name':'Integrity audit', 'status':'passed', 'mode':'replay', 'finished_at':now(),
                  'original_id':saved['id'], 'original_case':saved['case_id'], 'mutations':names,
                  'summary':f"Replay of {saved['case_id']} · rejected {len(names)} mutations. No new RTL run.",
                  'checks':saved['checks']+[dict(name='Negative controls',ok=True,detail=', '.join(names))]}
        folder = STORE/active['id']
        folder.mkdir()
        (folder/'result.tmp').write_text(json.dumps(result,indent=2),encoding='utf8')
        (folder/'result.tmp').replace(folder/'result.json')
        return result

    def finish(self, active, saved):
        try:
            result = self.replay(active,saved) if saved else execute(active)
        except Exception as exc:
            result = dict(active,status='failed',name=active['case_id'],finished_at=now(),mode='replay' if saved else 'rtl',source_hash=self.source,
                          summary=f'Runner failure: {exc}',metrics={},checks=[],flows=[],samples=[])
        with self.lock:
            self.seen.add(result['id'])
            self.runs.appendleft(result)
            self.log(f"{result['case_id']} · {result['status']} · {result['summary']}")
            self.active = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def send(self, status, body, mime='application/json'):
        if not isinstance(body,bytes):
            body = json.dumps(body,allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', mime+'; charset=utf-8')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('X-Frame-Options','DENY')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def local(self):
        host = self.headers.get('Host','')
        port = self.server.server_port
        return host in (f'127.0.0.1:{port}',f'localhost:{port}') and self.headers.get('Origin','http://'+host)=='http://'+host

    def do_GET(self):
        if not self.local():
            return self.send(403,{'error':'Use the local runner URL'})
        if self.path=='/api/sensors':
            return self.send(200,sensor_view())
        if self.path in STATIC:
            file, mime = STATIC[self.path]
            if not (UI/file).is_file():
                return self.send(404,{'error':'Not found'})
            return self.send(200,(UI/file).read_bytes(),mime)
        if self.path=='/api/state':
            return self.send(200,self.server.bench.state())
        if re.fullmatch('/api/runs/[a-f0-9]{32}',self.path):
            for item in self.server.bench.state()['runs']:
                if item['id']==self.path.rsplit('/',1)[1]:
                    return self.send(200,item)
        self.send(404,{'error':'Not found'})

    def do_POST(self):
        if not self.local() or self.path!='/api/run':
            return self.send(403,{'error':'Local runner only'})
        if self.headers.get_content_type()!='application/json':
            return self.send(415,{'error':'JSON required'})
        try:
            n = int(self.headers.get('Content-Length','0'))
            if not 0<n<=256:
                raise ValueError()
            obj = json.loads(self.rfile.read(n))
            if not isinstance(obj,dict) or set(obj)!={'case_id'} or not isinstance(obj['case_id'],str):
                raise ValueError()
        except ValueError:
            return self.send(400,{'error':'Invalid request'})
        self.send(*self.server.bench.submit(obj['case_id']))


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port',type=int,default=8714)
    with ThreadingHTTPServer(('127.0.0.1',ap.parse_args().port),Handler) as server:
        server.bench = Instrument()
        print(f'AGG14 bench · http://127.0.0.1:{server.server_port}',flush=True)
        server.serve_forever()
