"""Interactive Dockerized MuJoCo demo: random ball launches & table bounces.

Serves a browser viewer (MJPEG stream + controls) over HTTP using CPU-only OSMesa
rendering so it runs on macOS, Linux, and Windows Docker without X11 forwarding.
Uses a 4 kHz demo timestep for responsive playback; not the 64 kHz offline audit.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
from pathlib import Path
import threading
import time

import mujoco
import numpy as np
from PIL import Image

from ping_pong_sim.playground import World

DEMO_TIMESTEP = 0.00025
DEMO_SOLREF = (-1e6, -100.0)
CAMERAS = ("overview", "side_view", "left_rgb", "right_rgb")

HTML_PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ping-Pong Robot — Random Ball Launcher Demo</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #0f1419; color: #e6edf3; display: flex; flex-direction: column; align-items: center; padding: 20px; gap: 14px; }
  h1 { margin: 0; font-size: 1.25rem; font-weight: 600; }
  .sub { color: #8b949e; font-size: 0.88rem; margin: -8px 0 4px; text-align: center; }
  .stage { background: #000; border: 1px solid #30363d; border-radius: 10px; overflow: hidden; max-width: 100%; box-shadow: 0 8px 28px rgba(0,0,0,.45); }
  .stage img { display: block; width: 640px; max-width: 94vw; height: auto; }
  .controls { display: flex; flex-wrap: wrap; gap: 8px; justify-content: center; max-width: 680px; }
  button { background: #21262d; color: #e6edf3; border: 1px solid #30363d; border-radius: 6px; padding: 8px 13px; cursor: pointer; font-size: 0.88rem; }
  button:hover { background: #30363d; }
  button.active { background: #1f6feb; border-color: #388bfd; }
  .stats { display: grid; grid-template-columns: repeat(auto-fit, minmax(140px, 1fr)); gap: 8px; width: 640px; max-width: 94vw; }
  .card { background: #161b22; border: 1px solid #30363d; border-radius: 8px; padding: 10px 12px; }
  .label { color: #8b949e; font-size: 0.75rem; text-transform: uppercase; letter-spacing: .04em; }
  .val { font-size: 1.0rem; font-weight: 600; margin-top: 3px; font-variant-numeric: tabular-nums; }
  .objective-graphs { width: 680px; max-width: 94vw; }
  .objective-graphs h2 { font-size: 1.1rem; margin: 0 0 6px; }
  .graph-note { color: #a7b4c4; font-size: .84rem; line-height: 1.5; margin: 0 0 12px; }
  .gauges { display: grid; grid-template-columns: repeat(2,minmax(0,1fr)); gap: 10px; }
  .gauge { padding: 13px; border: 1px solid #354252; border-radius: 10px; background: #161f2a; min-width: 0; }
  .gauge-top { display: flex; justify-content: space-between; gap: 8px; align-items: baseline; }
  .gauge-name { font-weight: 600; font-size: .94rem; }
  .gauge-ratio { font-size: 1.02rem; font-weight: 700; color: #f5bb65; font-variant-numeric: tabular-nums; }
  .gauge.pending .gauge-ratio { color: #89baff; }
  .gauge-caption { font-size: .77rem; color: #a7b4c4; min-height: 2.4em; margin-top: 6px; }
  .gauge svg { width: 100%; height: auto; display: block; overflow: visible; }
  summary { cursor: pointer; color: #a7b4c4; padding: 8px 0; }
  @media (max-width: 540px) { .gauges { grid-template-columns: 1fr; } }
</style>
</head>
<body>
  <h1>Ping-Pong Simulation Demo — Random Ball Launcher</h1>
  <div class="sub">MuJoCo CPU-only (OSMesa) · Drag + Magnus lift · 4 kHz live demo mode</div>
  <div class="stage"><img src="/stream.mjpg" alt="Live MuJoCo simulation stream"></div>
  <div class="controls">
    <button onclick="ctl('launch')">Launch New Ball</button>
    <button id="pauseBtn" onclick="ctl('toggle_pause')">Pause</button>
    <button id="spd1" class="active" onclick="ctl('speed', 1.0)">1.0x Speed</button>
    <button id="spd05" onclick="ctl('speed', 0.5)">0.5x Slow-Mo</button>
  </div>
  <div class="controls">
    <button id="cam-overview" class="active" onclick="ctl('camera', 'overview')">Overview</button>
    <button id="cam-side_view" onclick="ctl('camera', 'side_view')">Side View</button>
    <button id="cam-left_rgb" onclick="ctl('camera', 'left_rgb')">Left Robot</button>
    <button id="cam-right_rgb" onclick="ctl('camera', 'right_rgb')">Right Robot</button>
  </div>
  <div id="objectiveControls" class="controls" style="display:none">
    <button onclick="ctl('replay')">Replay solution</button>
    <span>Same target, different scales:</span>
    <button onclick="ctl('preset','balanced')">Balanced</button>
    <button onclick="ctl('preset','position_first')">Position first</button>
    <button onclick="ctl('preset','velocity_first')">Velocity first</button>
    <button onclick="ctl('preset','spin_first')">Spin first</button>
    <button onclick="ctl('preset','time_first')">Time first</button>
  </div>
  <div id="inverseMetrics" class="sub"></div>
  <div id="timingMetrics" class="sub"></div>
  <section id="objectiveGraphs" class="objective-graphs" style="display:none" aria-labelledby="graphsTitle">
    <h2 id="graphsTitle">How far off is each objective?</h2>
    <p class="graph-note">Left is closer to the target. The dashed <b>1×</b> line is one error scale—not a pass/fail limit. All six charts use the same 0–4× axis. Blue diamond: prediction. Amber dot/bar: actual MuJoCo arrival.</p>
    <div id="objectiveGauges" class="gauges"></div>
  </section>
  <details id="objectiveTable" style="max-width:96vw;overflow:auto;display:none">
    <summary>Exact target, scale and measured numbers</summary>
    <p>All values are at the chosen arrival instant. Angle errors/scales are in degrees; direction values are unit vectors. Scales are preferences, not success tolerances.</p>
    <table style="border-collapse:collapse;font-size:0.8rem;text-align:right"><thead><tr>
      <th>Objective</th><th>Target</th><th>Scale</th><th>Predicted</th><th>MuJoCo actual</th><th>Actual error</th><th>Error / scale</th>
    </tr></thead><tbody id="objectiveRows"></tbody></table>
  </details>
  <div class="stats">
    <div class="card"><div class="label">Ball #</div><div class="val" id="ball">-</div></div>
    <div class="card"><div class="label">Table Bounces</div><div class="val" id="bounces">0</div></div>
    <div class="card"><div class="label">Launch Speed</div><div class="val" id="speed">-</div></div>
    <div class="card"><div class="label">Launch Spin</div><div class="val" id="spin">-</div></div>
    <div class="card"><div class="label">Net Contact</div><div class="val" id="net">No</div></div>
    <div class="card"><div class="label" id="fpsLabel">Render FPS</div><div class="val" id="fps">-</div></div>
  </div>
<script>
const OBJECTIVE_LABELS = {position:'Position', speed:'Speed', velocity_direction:'Velocity direction', spin_rate:'Spin rate', spin_direction:'Spin direction', arrival_time:'Arrival time'};
function gaugeModel(row) {
  const finite = v => typeof v === 'number' && Number.isFinite(v);
  const scaleOK = finite(row.scale) && row.scale > 0;
  const ratio = error => {
    const value = scaleOK && finite(error) ? Math.abs(error / row.scale) : null;
    return finite(value) ? value : null;
  };
  const actual = ratio(row.actual_error);
  const predicted = ratio(row.predicted_error);
  const x = ratio => ratio === null ? null : 16 + 264*Math.min(ratio,4)/4;
  return {actual,predicted,actualX:x(actual),predictedX:x(predicted),
          actualOverflow:actual !== null && actual > 4, predictedOverflow:predicted !== null && predicted > 4};
}
function renderObjectiveGauges(rows) {
  const container = document.getElementById('objectiveGauges');
  container.replaceChildren();
  document.getElementById('objectiveGraphs').style.display = rows.length ? 'block' : 'none';
  for (const row of rows) {
    const model = gaugeModel(row);
    const actual = model.actual !== null;
    const ratio = actual ? model.actual : model.predicted;
    const name = OBJECTIVE_LABELS[row.name] || row.name;
    const card = document.createElement('article');
    card.className = 'gauge' + (actual ? '' : ' pending');
    const top = document.createElement('div'); top.className = 'gauge-top';
    const title = document.createElement('span'); title.className = 'gauge-name'; title.textContent = name;
    const badge = document.createElement('span'); badge.className = 'gauge-ratio';
    badge.textContent = ratio === null ? 'Awaiting solution' : ratio.toFixed(2)+'× scale';
    top.append(title,badge); card.appendChild(top);
    const svg = document.createElementNS('http://www.w3.org/2000/svg','svg');
    svg.setAttribute('viewBox','0 0 296 62'); svg.setAttribute('role','img');
    svg.setAttribute('aria-label',name+': '+(actual?'actual':'predicted')+' absolute error '+(ratio===null?'unavailable':ratio.toFixed(3)+' error scales')+'. One scale is a preference, not a success threshold.');
    function shape(tag, attributes, text) {
      const node = document.createElementNS('http://www.w3.org/2000/svg',tag);
      for (const [key,value] of Object.entries(attributes)) node.setAttribute(key,String(value));
      if (text !== undefined) node.textContent = text;
      svg.appendChild(node); return node;
    }
    shape('rect',{x:16,y:17,width:264,height:17,rx:5,fill:'#273444'});
    shape('rect',{x:16,y:17,width:66,height:17,rx:5,fill:'#344b62'});
    if (actual) {
      shape('rect',{x:16,y:21,width:Math.max(0,model.actualX-16),height:9,rx:4,fill:'#f5bb65'});
      shape('circle',{cx:model.actualX,cy:25.5,r:5,fill:'#f5bb65',stroke:'#101820','stroke-width':1.5});
      if(model.actualOverflow) shape('path',{d:'M 274 17 L 286 25 L 274 34',fill:'none',stroke:'#f5bb65','stroke-width':2});
    }
    shape('line',{x1:82,x2:82,y1:8,y2:40,stroke:'#e4edf7','stroke-width':1.5,'stroke-dasharray':'3 3'});
    if(model.predictedX !== null) {
      const x=model.predictedX;
      shape('path',{d:'M '+x+' 12 l 5 -5 l 5 5 l -5 5 Z',transform:'translate(-5 0)',fill:'#89baff',stroke:'#0f1419','stroke-width':1});
      if(model.predictedOverflow) shape('text',{x:280,y:9,fill:'#89baff','font-size':9,'text-anchor':'end'},'>4 predicted');
    }
    for(let n=0;n<=4;n++) shape('text',{x:16+66*n,y:54,fill:n===1?'#e4edf7':'#a7b4c4','font-size':10,'text-anchor':'middle'},n+'×');
    card.appendChild(svg);
    const caption=document.createElement('div'); caption.className='gauge-caption';
    if(ratio===null) caption.textContent='No finite error available yet.';
    else {
      const signed=actual?row.actual_error:row.predicted_error;
      let direction='';
      if(row.name==='speed') direction=signed<0?'slower':signed>0?'faster':'on target';
      if(row.name==='spin_rate') direction=signed<0?'less spin':signed>0?'more spin':'on target';
      if(row.name==='arrival_time') direction=signed<0?'early':signed>0?'late':'on time';
      caption.textContent=(actual?'Measured at arrival':'Prediction only · awaiting arrival')+(direction?' · '+direction:'')+(ratio>4?' · exceeds chart; exact ratio shown above':'');
    }
    card.appendChild(caption); container.appendChild(card);
  }
}
async function ctl(action, value) {
  await fetch('/control', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({action, value})});
  poll();
}
async function poll() {
  try {
    const s = await (await fetch('/status')).json();
    if (s.mode === 'inverse') {
      document.querySelector('h1').textContent = 'Inverse Shot Search - MuJoCo Replay';
      document.title = 'Inverse Shot Replay';
      document.querySelector('.sub').textContent = (s.search_state ? 'Buffered' : 'Live') + ' MuJoCo replay | Blue/cyan target/actual V | Pink/purple target/actual spin (frozen at arrival afterward)';
      const error = s.actual_position_error_m == null ? 'pending' : (1000*s.actual_position_error_m).toFixed(2) + ' mm';
      document.getElementById('fpsLabel').textContent = s.search_state ? 'Recorded clip FPS' : 'Render FPS';
      const ms = v => v == null ? '-' : (1000*v).toFixed(1)+' ms';
      document.getElementById('timingMetrics').textContent = 'Search: '+ms(s.search_elapsed_s)+' / '+(s.search_budget_ms ?? s.requested_search_budget_ms ?? '-')+' ms budget | Evaluations: '+(s.search_evaluations ?? '-')+' | Overrun: '+(s.search_overrun_ms ?? 0).toFixed(1)+' ms | Physics + render: '+ms(s.replay_render_elapsed_s)+' | Worker preparation: '+ms(s.preparation_elapsed_s)+' (excludes startup/queue/transfer; cooperative deadline)';
      const load = s.search_state || 'live';
      document.getElementById('inverseMetrics').textContent = 'Displayed seed/preset: ' + (s.displayed_seed ?? s.seed ?? '-') + '/' + (s.displayed_preset ?? s.preset ?? '-') + ' | Requested: ' + (s.requested_seed ?? s.seed ?? '-') + '/' + (s.requested_preset ?? s.preset ?? '-') + ' | Search: ' + load + ' | Solver: ' + (s.solver_status || '-') + ' | Target error: ' + error + ' | Contacts: ' + ((s.contacts_before_arrival || []).join(', ') || 'none') + (s.error ? ' | ' + s.error : '');
      document.getElementById('objectiveControls').style.display = s.objectives === 'all' || s.search_state ? 'flex' : 'none';
      document.getElementById('objectiveTable').style.display = s.metric_rows ? 'block' : 'none';
      renderObjectiveGauges(s.metric_rows || []);
      const format = v => v == null ? '-' : Array.isArray(v) ? '[' + v.map(x=>Number(x).toFixed(3)).join(', ') + ']' : Number(v).toPrecision(4);
      const body = document.getElementById('objectiveRows');
      body.replaceChildren();
      for (const r of s.metric_rows || []) {
        const tr = document.createElement('tr');
        for (const v of [r.name, format(r.target), format(r.scale)+' '+r.unit, format(r.predicted), format(r.actual), format(r.actual_error)+' '+r.unit, format(r.normalized_actual_error)]) {
          const td = document.createElement('td'); td.textContent = v; td.style.padding = '6px'; tr.appendChild(td);
        }
        body.appendChild(tr);
      }
    }
    document.getElementById('ball').textContent = s.ball_count;
    document.getElementById('bounces').textContent = s.table_bounces;
    document.getElementById('speed').textContent = s.launch_speed_m_s.toFixed(2) + ' m/s';
    document.getElementById('spin').textContent = s.launch_spin_rad_s.toFixed(0) + ' rad/s';
    document.getElementById('net').textContent = s.net_hit ? 'Yes' : 'No';
    document.getElementById('fps').textContent = s.render_fps.toFixed(1);
    document.getElementById('pauseBtn').textContent = s.paused ? 'Resume' : 'Pause';
    document.getElementById('spd1').classList.toggle('active', s.playback_speed >= 0.9);
    document.getElementById('spd05').classList.toggle('active', s.playback_speed < 0.9);
    for (const c of ['overview', 'side_view', 'left_rgb', 'right_rgb']) {
      document.getElementById('cam-' + c).classList.toggle('active', s.camera === c);
    }
  } catch (e) {}
}
setInterval(poll, 350);
poll();
</script>
</body>
</html>
"""


class RandomBallLauncherDemo:
    """Launches randomized balls from one side of the table and tracks bounces."""

    def __init__(self, seed=0, launch_side="left"):
        if launch_side not in ("left", "right", "alternate"):
            raise ValueError("launch_side must be left, right, or alternate")
        self.world = World(seed=seed, aerodynamics=True)
        self.world.model.opt.timestep = DEMO_TIMESTEP
        for name in ("ball_table", "ball_net", "ball_left_racket", "ball_right_racket"):
            pair_id = self.world.model.pair(name).id
            self.world.model.pair_solref[pair_id] = DEMO_SOLREF
        self.table_geom = self.world.model.geom("table").id
        self.net_geom = self.world.model.geom("net").id
        self.ball_geom = self.world.model.geom("ball_geom").id
        self.rng = np.random.default_rng(seed)
        self.launch_side = launch_side
        self.ball_count = 0
        self.table_bounces = 0
        self.net_hit = False
        self.ball_age = 0.0
        self._touching_table = False
        self.last_launch = {}
        self.launch_random_ball()

    def launch_random_ball(self):
        self.ball_count += 1
        if self.launch_side == "left":
            side = -1.0
        elif self.launch_side == "right":
            side = 1.0
        else:
            side = -1.0 if self.ball_count % 2 == 1 else 1.0

        x0 = side * float(self.rng.uniform(1.05, 1.32))
        y0 = float(self.rng.uniform(-0.55, 0.55))
        z0 = float(self.rng.uniform(0.96, 1.22))

        tx = -side * float(self.rng.uniform(0.35, 1.15))
        ty = float(self.rng.uniform(-0.58, 0.58))
        tz = 0.78

        flight_t = float(self.rng.uniform(0.38, 0.60))
        vx = (tx - x0) / flight_t * 1.09
        vy = (ty - y0) / flight_t * 1.07
        vz = (tz - z0 + 0.5 * 9.81 * flight_t * flight_t) / flight_t + 0.14

        spin = np.array([
            float(self.rng.uniform(-25.0, 25.0)),
            float(self.rng.uniform(-90.0, 90.0)),
            float(self.rng.uniform(-45.0, 45.0)),
        ])

        w = self.world
        w.data.qpos[w.ball_q : w.ball_q + 3] = [x0, y0, z0]
        w.data.qpos[w.ball_q + 3 : w.ball_q + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[:] = 0.0
        w.data.qvel[w.ball_v : w.ball_v + 3] = [vx, vy, vz]
        w.data.qvel[w.ball_v + 3 : w.ball_v + 6] = spin
        w.data.ctrl[:] = 0.0
        mujoco.mj_forward(w.model, w.data)

        self.table_bounces = 0
        self.net_hit = False
        self.ball_age = 0.0
        self._touching_table = False
        self.last_launch = {
            "side": "left" if side < 0 else "right",
            "position": [x0, y0, z0],
            "velocity": [vx, vy, vz],
            "spin": spin.tolist(),
            "speed_m_s": float(np.linalg.norm([vx, vy, vz])),
            "spin_rad_s": float(np.linalg.norm(spin)),
        }
        return self.last_launch

    def step_once(self):
        w = self.world
        w.data.xfrc_applied[w.ball_body] = 0.0
        if w.aerodynamics:
            rot = np.empty(9)
            mujoco.mju_quat2Mat(rot, w.data.qpos[w.ball_q + 3 : w.ball_q + 7])
            spin = rot.reshape(3, 3) @ w.data.qvel[w.ball_v + 3 : w.ball_v + 6]
            force, torque = w.aerodynamics.wrench(w.data.qvel[w.ball_v : w.ball_v + 3], spin)
            w.data.xfrc_applied[w.ball_body, :3] = force
            w.data.xfrc_applied[w.ball_body, 3:] = torque
        w.data.ctrl[:] = 0.0
        mujoco.mj_step(w.model, w.data)
        self.ball_age += float(w.model.opt.timestep)

        touching_table = False
        for c in w.data.contact:
            pair = {int(c.geom1), int(c.geom2)}
            if pair == {self.ball_geom, self.table_geom}:
                touching_table = True
            elif pair == {self.ball_geom, self.net_geom}:
                self.net_hit = True
        if touching_table and not self._touching_table:
            self.table_bounces += 1
        self._touching_table = touching_table

    def should_relaunch(self):
        pos = self.world.data.qpos[self.world.ball_q : self.world.ball_q + 3]
        return bool(
            pos[2] < 0.35
            or abs(pos[0]) > 2.1
            or abs(pos[1]) > 1.3
            or self.ball_age >= 2.5
        )

    def advance(self, sim_seconds):
        steps = max(1, int(round(sim_seconds / float(self.world.model.opt.timestep))))
        relaunched = False
        for _ in range(steps):
            self.step_once()
            if self.should_relaunch():
                self.launch_random_ball()
                relaunched = True
        return relaunched


class DemoStreamState:
    """Owns the single OSMesa renderer thread and publishes frames to HTTP clients."""

    def __init__(self, demo, width=640, height=360, fps=15.0, camera="overview"):
        self.demo = demo
        self.width = width
        self.height = height
        self.target_fps = fps
        self.camera = camera
        self.paused = False
        self.playback_speed = 1.0
        self.render_fps = 0.0
        self.latest_jpeg = b""
        self.frame_index = 0
        self.pending_launch = False
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.frame_ready = threading.Condition(self.lock)
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self.stop_event.set()
        with self.frame_ready:
            self.frame_ready.notify_all()
        self._thread.join(timeout=5.0)

    def handle_control(self, action, value=None):
        with self.lock:
            if action == "launch":
                self.pending_launch = True
            elif action == "toggle_pause":
                self.paused = not self.paused
            elif action == "camera" and value in CAMERAS:
                self.camera = value
            elif action == "speed" and isinstance(value, (int, float)) and 0.1 <= value <= 2.0:
                self.playback_speed = float(value)

    def status(self):
        with self.lock:
            result = {
                "ball_count": self.demo.ball_count,
                "table_bounces": self.demo.table_bounces,
                "net_hit": self.demo.net_hit,
                "launch_side": self.demo.last_launch.get("side", "left"),
                "launch_speed_m_s": self.demo.last_launch.get("speed_m_s", 0.0),
                "launch_spin_rad_s": self.demo.last_launch.get("spin_rad_s", 0.0),
                "camera": self.camera,
                "paused": self.paused,
                "playback_speed": self.playback_speed,
                "render_fps": self.render_fps,
                "sim_time_s": float(self.demo.world.data.time),
            }
            if hasattr(self.demo, "replay_status"):
                result.update(self.demo.replay_status())
            return result

    def _run(self):
        frame_dt = 1.0 / self.target_fps
        with mujoco.Renderer(self.demo.world.model, height=self.height, width=self.width) as renderer:
            last_time = time.perf_counter()
            while not self.stop_event.is_set():
                t0 = time.perf_counter()
                with self.lock:
                    camera = self.camera
                    paused = self.paused
                    speed = self.playback_speed
                    do_launch = self.pending_launch
                    self.pending_launch = False
                # Keep status snapshots coherent while a new inverse problem
                # is solved and installed. Controls may wait for that search.
                with self.lock:
                    if do_launch:
                        self.demo.launch_random_ball()
                    elif not paused:
                        self.demo.advance(frame_dt * speed)

                renderer.update_scene(self.demo.world.data, camera=camera)
                if hasattr(self.demo, "decorate_scene"):
                    self.demo.decorate_scene(renderer.scene)
                rgb = renderer.render()
                if hasattr(self.demo, "annotate_frame"):
                    rgb = self.demo.annotate_frame(rgb)
                buf = io.BytesIO()
                Image.fromarray(rgb).save(buf, format="JPEG", quality=82)
                jpeg = buf.getvalue()

                now = time.perf_counter()
                elapsed = now - last_time
                last_time = now
                with self.frame_ready:
                    self.latest_jpeg = jpeg
                    self.frame_index += 1
                    if elapsed > 0:
                        self.render_fps = 0.7 * self.render_fps + 0.3 * (1.0 / elapsed) if self.render_fps else (1.0 / elapsed)
                    self.frame_ready.notify_all()

                sleep_s = frame_dt - (time.perf_counter() - t0)
                if sleep_s > 0:
                    self.stop_event.wait(sleep_s)


def make_handler(state):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/status":
                body = json.dumps(state.status()).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/frame.jpg":
                with state.frame_ready:
                    if not state.latest_jpeg:
                        state.frame_ready.wait(timeout=5.0)
                    jpeg = state.latest_jpeg
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.end_headers()
                self.wfile.write(jpeg)
            elif self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                seen = -1
                try:
                    while not state.stop_event.is_set():
                        with state.frame_ready:
                            state.frame_ready.wait_for(
                                lambda: state.frame_index != seen or state.stop_event.is_set(),
                                timeout=2.0,
                            )
                            if state.stop_event.is_set():
                                break
                            seen = state.frame_index
                            jpeg = state.latest_jpeg
                        if not jpeg:
                            continue
                        header = (
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header + jpeg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path != "/control":
                self.send_error(404)
                return
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(min(length, 4096))
            try:
                payload = json.loads(raw.decode("utf-8"))
            except json.JSONDecodeError:
                self.send_error(400)
                return
            state.handle_control(payload.get("action"), payload.get("value"))
            body = json.dumps(state.status()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Handler


def export_gif(output_path, balls=3, seed=0, launch_side="left", camera="overview", width=480, height=300, fps=15):
    demo = RandomBallLauncherDemo(seed=seed, launch_side=launch_side)
    frames = []
    frame_dt = 1.0 / fps
    bounced_balls = 0
    with mujoco.Renderer(demo.world.model, height=height, width=width) as renderer:
        while demo.ball_count <= balls:
            renderer.update_scene(demo.world.data, camera=camera)
            frames.append(Image.fromarray(renderer.render().copy()))
            prev_bounces = demo.table_bounces
            relaunched = demo.advance(frame_dt)
            if relaunched:
                if prev_bounces > 0:
                    bounced_balls += 1
                if demo.ball_count > balls:
                    break
            if len(frames) >= balls * fps * 3:
                break
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(
        out,
        save_all=True,
        append_images=frames[1:],
        duration=int(round(1000 / fps)),
        loop=0,
        optimize=True,
    )
    return {"path": str(out), "frames": len(frames), "balls": balls, "bounced_balls": bounced_balls}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=int(os.environ.get("PORT", "8080")))
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--launch-side", choices=["left", "right", "alternate"], default="left")
    parser.add_argument("--camera", choices=list(CAMERAS), default="overview")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--export-gif", help="Export an animated GIF of random launches instead of serving HTTP")
    parser.add_argument("--balls", type=int, default=3)
    args = parser.parse_args()

    if args.export_gif:
        info = export_gif(
            args.export_gif,
            balls=args.balls,
            seed=args.seed,
            launch_side=args.launch_side,
            camera=args.camera,
            width=args.width,
            height=args.height,
            fps=int(args.fps),
        )
        print(json.dumps(info, indent=2))
        return

    demo = RandomBallLauncherDemo(seed=args.seed, launch_side=args.launch_side)
    state = DemoStreamState(demo, width=args.width, height=args.height, fps=args.fps, camera=args.camera)
    state.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    print(f"Ping-pong demo running at http://localhost:{args.port} (camera={args.camera}, launch_side={args.launch_side})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        state.stop()


if __name__ == "__main__":
    main()
