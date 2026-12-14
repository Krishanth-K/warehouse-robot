"""Browser control panel for the hybrid demo.

The panel only reports FACTS (a human appeared, the plan crosses the zone) and
sends ordinary Nav2 goals. It never publishes /speed_limit, /cmd_vel or any
action choice: those come from ontology_node.  The page shows what the ontology
decided by reading /active_situation, /ontology_state and /speed_limit.

Hybrid: position (/odom) and motion are the real robot's. Only the human and
restricted-zone-path facts can be injected.

Run:  ros2 run startover control_panel_node   ->  http://localhost:8080
"""
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float32, String

WAYPOINTS = {
    "base_station": (0.0, 0.0),
    "shelf": (4.0, 1.5),
    "assembly_line": (-3.0, 2.0),
}
# A short path through the middle of the restricted zone (1,3)-(3,5).
ZONE_PATH = [(2.0, 2.5), (2.0, 3.5), (2.0, 4.5)]

PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="light">
<title>Robot control: ontology demo</title>
<style>
:root{--paper:#f5f3ee;--sheet:#fdfcf9;--ink:#1d1d1b;--mute:#6f6c63;--rule:#d6d2c6;--green:#1f6b4f;--red:#b23a1e;--amber:#9a6a00;--blue:#234a7a}
*{box-sizing:border-box}
body{margin:0;background:var(--paper);color:var(--ink);font:14px/1.45 "Helvetica Neue",Helvetica,Arial,sans-serif}
header{display:flex;justify-content:space-between;align-items:baseline;padding:14px 22px;border-bottom:2px solid var(--ink);background:var(--sheet)}
header h1{font-size:16px;margin:0;font-weight:700;letter-spacing:.01em}
header span{font:12px ui-monospace,Menlo,Consolas,monospace;color:var(--mute)}
#conn.bad{color:var(--red)}
.wrap{display:grid;grid-template-columns:340px 1fr;gap:0;min-height:calc(100vh - 50px)}
@media(max-width:820px){.wrap{grid-template-columns:1fr}}
aside{border-right:1px solid var(--rule);background:var(--sheet);padding:0 0 20px}
@media(max-width:820px){aside{border-right:0;border-bottom:1px solid var(--rule)}}
.blk{padding:16px 22px;border-bottom:1px solid var(--rule)}
h2{font-size:11px;font-weight:700;text-transform:uppercase;letter-spacing:.09em;color:var(--mute);margin:0 0 10px}
button{font:inherit;color:var(--ink);background:var(--sheet);border:1px solid var(--ink);border-radius:2px;padding:7px 11px;margin:0 6px 6px 0;cursor:pointer}
button:hover{background:#ece9df}
button.on{background:var(--red);border-color:var(--red);color:#fff}
button.solid{background:var(--ink);color:var(--sheet)}button.solid:hover{background:#3a3a36}
button.quiet{border-color:var(--rule);color:var(--mute)}
.note{color:var(--mute);font-size:12.5px;margin:4px 0 0}
.mono{font:12.5px ui-monospace,Menlo,Consolas,monospace}
.read{font:600 22px ui-monospace,Menlo,Consolas,monospace}
label.f{display:block;font-size:12px;color:var(--mute);margin:8px 0 3px}
input[type=number]{font:inherit;width:84px;padding:6px 7px;border:1px solid var(--ink);border-radius:2px;background:#fff;margin-right:6px}
main{padding:0 0 30px;min-width:0}
main .blk{background:transparent}
table{width:100%;border-collapse:collapse}
th{font-size:11px;text-transform:uppercase;letter-spacing:.07em;color:var(--mute);text-align:left;font-weight:600;padding:0 10px 6px 0;border-bottom:1px solid var(--ink)}
td{padding:8px 10px 8px 0;border-bottom:1px solid var(--rule);vertical-align:top}
td.n{font-weight:600}
.st{display:inline-block;width:9px;height:9px;margin-right:6px;border:1px solid var(--mute);vertical-align:-1px}
.st.live{background:var(--green);border-color:var(--green)}.st.seen{background:var(--amber);border-color:var(--amber)}
.ok{color:var(--green)}.bad{color:var(--red)}.dim{color:var(--mute)}
ul#feed{list-style:none;margin:0;padding:0;max-height:340px;overflow:auto;border-top:1px solid var(--ink)}
#feed li{display:grid;grid-template-columns:62px 82px 1fr;gap:8px;padding:6px 0;border-bottom:1px solid var(--rule)}
#feed .k{font-size:11px;text-transform:uppercase;letter-spacing:.06em}
.k.situation{color:var(--blue)}.k.action{color:var(--green)}.k.effect{color:var(--amber)}.k.fact{color:var(--red)}.k.nav{color:var(--mute)}.k.warn{color:var(--red)}
#toasts{position:fixed;right:16px;bottom:16px;display:flex;flex-direction:column;gap:8px;z-index:9;max-width:340px}
.toast{background:var(--sheet);border:1px solid var(--ink);border-left-width:5px;padding:9px 12px;box-shadow:3px 3px 0 rgba(0,0,0,.12);font-size:13px}
.toast b{display:block;font-size:11px;text-transform:uppercase;letter-spacing:.07em;color:var(--mute);margin-bottom:2px}
.toast.action{border-left-color:var(--green)}.toast.effect{border-left-color:var(--amber)}.toast.situation{border-left-color:var(--blue)}.toast.warn,.toast.fact{border-left-color:var(--red)}
</style></head><body>
<header><h1>Robot control: ontology demo</h1><span id="conn">connecting</span></header>
<div class="wrap">
<aside>
 <div class="blk"><h2>Inject a fact</h2>
  <button id="b-human" onclick="tog('human')">Human near</button>
  <button id="b-zone" onclick="tog('zone_path')">Path crosses zone</button><br>
  <button class="quiet" onclick="pulse('human',5)">Human for 5 s</button>
  <button class="quiet" onclick="pulse('zone_path',6)">Zone path for 6 s</button>
  <p class="note">These only state what is true. The robot's response comes from the ontology.</p></div>
 <div class="blk"><h2>Target</h2>
  <label class="f">Map position in metres</label>
  <input id="tx" type="number" step="0.1" value="2.0" aria-label="x"><input id="ty" type="number" step="0.1" value="0.0" aria-label="y">
  <button class="solid" onclick="goxy()">Go</button>
  <div style="margin-top:8px" id="goals"></div>
  <button onclick="post('/api/cancel')">Cancel goal</button>
  <p class="note" id="nav">idle</p></div>
 <div class="blk"><h2>Robot now</h2>
  <div class="read" id="pos">-</div>
  <p class="note">speed limit <b id="lim">-</b> m/s &middot; filter <b id="clamp">-</b></p></div>
 <div class="blk"><h2>Alerts</h2>
  <label><input type="checkbox" id="snd"> Beep on ontology action</label></div>
</aside>
<main>
 <div class="blk"><h2>Is the ontology really being used?</h2>
  <table><thead><tr><th>Situation</th><th>Detected</th><th>Ontology chose</th><th>Result</th></tr></thead><tbody id="ver"></tbody></table>
  <p class="note">A row turns green only when the ontology node published a traversal for that situation. Rows without an action were seen but the ontology did nothing (no plan, or the action already ran once).</p></div>
 <div class="blk"><h2>Event log</h2><ul id="feed"></ul></div>
</main></div>
<div id="toasts"></div>
<script>
const $=id=>document.getElementById(id);
const esc=t=>String(t==null?'':t).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
async function post(u,b){try{await fetch(u,{method:'POST',body:JSON.stringify(b||{})})}catch(e){}}
function tog(k){post('/api/fact',{name:k,value:!(window.S&&window.S.facts[k])})}
function pulse(k,s){post('/api/fact',{name:k,value:true,seconds:s})}
function goxy(){post('/api/goal',{x:parseFloat($('tx').value),y:parseFloat($('ty').value)})}
let lastId=0,first=true;
function toast(e){const d=document.createElement('div');d.className='toast '+e.kind;d.innerHTML='<b>'+esc(e.kind)+'</b>'+esc(e.text);$('toasts').appendChild(d);setTimeout(()=>d.remove(),6000);while($('toasts').children.length>4)$('toasts').firstChild.remove()}
function beep(){try{const c=new (window.AudioContext||window.webkitAudioContext)(),o=c.createOscillator(),g=c.createGain();o.frequency.value=660;g.gain.value=.05;o.connect(g);g.connect(c.destination);o.start();o.stop(c.currentTime+.12)}catch(e){}}
function cell(r){
 if(!r.action)return '<span class="dim">'+(r.seen?'nothing yet':'-')+'</span>';
 return esc(r.action)+'<div class="dim mono">'+esc(r.plan)+(r.norm?' / '+esc(r.norm):'')+'</div>'}
async function tick(){
 try{const S=await (await fetch('/api/state')).json();window.S=S;
  $('conn').textContent='connected';$('conn').className='';
  $('b-human').classList.toggle('on',S.facts.human);$('b-zone').classList.toggle('on',S.facts.zone_path);
  $('pos').textContent=S.pos?'('+S.pos[0].toFixed(2)+', '+S.pos[1].toFixed(2)+')':'no /odom';
  $('lim').textContent=S.speed_limit==null?'-':S.speed_limit.toFixed(2);
  $('clamp').textContent=S.clamped?'limiting speed':'passing through';
  $('nav').textContent=S.nav;
  if(!$('goals').children.length)Object.keys(S.waypoints).forEach(w=>{const b=document.createElement('button');b.textContent=w.replace('_',' ');b.onclick=()=>post('/api/goal',{waypoint:w});$('goals').appendChild(b)});
  $('ver').innerHTML=S.verify.map(r=>{
   const dot='<span class="st '+(r.active?'live':(r.seen?'seen':''))+'"></span>';
   const det=r.active?'now':(r.seen?'earlier':'<span class="dim">not yet</span>');
   let res='<span class="dim">-</span>';
   if(r.status)res='<span class="'+(r.ok?'ok':'bad')+'">'+esc(r.status)+'</span>'+(r.effect?'<div class="dim">'+esc(r.effect)+'</div>':'');
   return '<tr><td class="n">'+dot+esc(r.name)+'</td><td>'+det+'</td><td>'+cell(r)+'</td><td>'+res+'</td></tr>'}).join('');
  $('feed').innerHTML=S.events.slice().reverse().map(e=>'<li><span class="mono dim">'+esc(e.t)+'</span><span class="k '+e.kind+'">'+esc(e.kind)+'</span><span>'+esc(e.text)+'</span></li>').join('')||'<li><span></span><span></span><span class="dim">no events yet</span></li>';
  S.events.filter(e=>e.id>lastId).forEach(e=>{if(!first&&e.kind!=='nav'){toast(e);if(e.kind==='action'&&$('snd').checked)beep()}lastId=Math.max(lastId,e.id)});
  first=false;
 }catch(e){$('conn').textContent='no connection to node';$('conn').className='bad'}
 setTimeout(tick,500)}
window.S={facts:{}};tick();
</script></body></html>"""


GOOD_STATUS = ("SYNC_SUCCESS", "ASYNC_STARTED")
KNOWN_SITUATIONS = [
    "System_Startup_Sit",
    "At_Base_Station_Sit",
    "Human_Proximity_Sit",
    "Restricted_Zone_Path_Sit",
    "At_Shelf_Sit",
    "At_Assembly_Line_Sit",
]


class ControlPanel(Node):
    def __init__(self):
        super().__init__("control_panel_node")
        self.lock = threading.RLock()
        self.facts = {"human": False, "zone_path": False}
        self.fact_until = {}
        self.pos = None
        self.situations = set()
        self.seen = set()
        self.speed_limit = None
        self.nav_text = "idle"
        self.goal_handle = None
        # Verification state: what the ontology node actually did, per situation.
        self.verify = {}
        self.logged_keys = set()
        self.events = deque(maxlen=200)
        self.event_id = 0
        # Velocity filter observation (/cmd_vel_nav in, /cmd_vel out).
        self.nav_v = (0.0, 0.0)
        self.out_v = (0.0, 0.0)
        self.clamped = False

        self.humans_pub = self.create_publisher(String, "/humans", 10)
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.create_subscription(String, "/active_situation", self._sits, 10)
        self.create_subscription(String, "/ontology_state", self._state, 10)
        self.create_subscription(Float32, "/speed_limit", self._limit, 10)
        self.create_subscription(Twist, "/cmd_vel_nav", self._nav_v, 10)
        self.create_subscription(Twist, "/cmd_vel", self._out_v, 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # Fact injection: a rate fast enough to outlast real Nav2 /plan messages.
        self.create_timer(0.2, self._inject)
        self.create_timer(0.5, self._check_clamp)

    # -- event log -----------------------------------------------------------
    def event(self, kind, text):
        with self.lock:
            self.event_id += 1
            self.events.append({
                "id": self.event_id,
                "t": time.strftime("%H:%M:%S"),
                "kind": kind,
                "text": text,
            })

    # -- subscriptions -------------------------------------------------------
    def _odom(self, m):
        with self.lock:
            self.pos = (m.pose.pose.position.x, m.pose.pose.position.y)

    def _sits(self, m):
        new = {s.strip() for s in m.data.split(",") if s.strip()}
        with self.lock:
            for s in sorted(new - self.situations):
                self.event("situation", f"{s} detected")
                self.seen.add(s)
            for s in sorted(self.situations - new):
                self.event("situation", f"{s} cleared")
                # Allow the same action to be logged again if it re-triggers.
                self.logged_keys = {k for k in self.logged_keys if k[0] != s}
            self.situations = new

    def _state(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            for t in d.get("traversals", []):
                sit = t.get("situation")
                status = t.get("dispatch_status")
                v = self.verify.setdefault(sit, {})
                v.update(
                    action=t.get("agent_action"),
                    plan=t.get("plan"),
                    norm=t.get("norm"),
                    status=status,
                    ok=status in GOOD_STATUS,
                )
                key = (sit, t.get("agent_action"), status)
                if key in self.logged_keys:
                    continue
                self.logged_keys.add(key)
                self.event(
                    "action" if status in GOOD_STATUS else "warn",
                    f"Ontology: {sit} -> {t.get('plan')} -> {t.get('agent_action')} ({status})",
                )

    def _limit(self, m):
        val = round(float(m.data), 2)
        with self.lock:
            changed = self.speed_limit != val
            self.speed_limit = val
            if changed:
                self.event("effect", f"Speed limit is now {val:.2f} m/s")
                v = self.verify.setdefault("Human_Proximity_Sit", {})
                if val < 1.0:
                    v["effect"] = f"speed limit {val:.2f} m/s seen on /speed_limit"
                elif v.get("effect"):
                    v["effect"] = "speed limit restored after human cleared"

    def _nav_v(self, m):
        with self.lock:
            self.nav_v = (abs(m.linear.x), time.time())

    def _out_v(self, m):
        with self.lock:
            self.out_v = (abs(m.linear.x), time.time())

    def _check_clamp(self):
        now = time.time()
        with self.lock:
            fresh = now - self.nav_v[1] < 1.0 and now - self.out_v[1] < 1.0
            clamped = fresh and self.nav_v[0] > self.out_v[0] + 0.02
            if clamped != self.clamped:
                self.clamped = clamped
                if clamped:
                    self.event(
                        "effect",
                        f"Velocity filter cut {self.nav_v[0]:.2f} to {self.out_v[0]:.2f} m/s",
                    )
                    v = self.verify.setdefault("Human_Proximity_Sit", {})
                    v["effect"] = "robot command was cut by the speed limit"

    # -- fact injection ------------------------------------------------------
    def set_fact(self, name, value, seconds=None):
        if name not in self.facts:
            return
        with self.lock:
            if self.facts[name] != bool(value):
                self.event("fact", f"Injected: {name} {'on' if value else 'off'}"
                           + (f" for {seconds} s" if value and seconds else ""))
            self.facts[name] = bool(value)
            if value and seconds:
                self.fact_until[name] = time.time() + float(seconds)
            else:
                self.fact_until.pop(name, None)
        if name == "human" and not value:
            self.humans_pub.publish(String(data="clear"))

    def _inject(self):
        now = time.time()
        with self.lock:
            for k, t in list(self.fact_until.items()):
                if now > t:
                    self.facts[k] = False
                    del self.fact_until[k]
                    self.event("fact", f"Injected: {k} off (timer)")
                    if k == "human":
                        self.humans_pub.publish(String(data="clear"))
            human, zone = self.facts["human"], self.facts["zone_path"]
        if human:
            self.humans_pub.publish(String(data="near"))
        if zone:
            p = Path()
            p.header.frame_id = "map"
            p.header.stamp = self.get_clock().now().to_msg()
            for x, y in ZONE_PATH:
                ps = PoseStamped()
                ps.header = p.header
                ps.pose.position.x, ps.pose.position.y = x, y
                ps.pose.orientation.w = 1.0
                p.poses.append(ps)
            self.plan_pub.publish(p)

    # -- navigation (ordinary Nav2 goal; the ontology may override it) -------
    def send_goal(self, waypoint=None, x=None, y=None):
        if waypoint in WAYPOINTS:
            x, y = WAYPOINTS[waypoint]
            label = waypoint
        else:
            try:
                x, y = float(x), float(y)
            except (TypeError, ValueError):
                return
            if not (math.isfinite(x) and math.isfinite(y)):
                return
            label = f"({x:.2f}, {y:.2f})"
        if not self.nav.wait_for_server(timeout_sec=1.0):
            self.nav_text = "Nav2 navigate_to_pose not available"
            self.event("warn", self.nav_text)
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.0
        self.nav_text = f"going to {label}"
        self.event("nav", f"Goal sent: {label}")
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._accepted(f, label))

    def _accepted(self, fut, label):
        h = fut.result()
        if not h.accepted:
            self.nav_text = f"goal {label} rejected"
            self.event("warn", self.nav_text)
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(lambda f: self._done(f, label))

    def _done(self, fut, label):
        status = fut.result().status
        self.nav_text = f"{label}: {'arrived' if status == 4 else 'ended (status %d)' % status}"
        self.event("nav", self.nav_text)

    def cancel(self):
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
        self.nav_text = "cancelled"
        self.event("nav", "Goal cancelled from panel")

    def snapshot(self):
        with self.lock:
            names = list(KNOWN_SITUATIONS) + sorted(
                (self.seen | set(self.verify)) - set(KNOWN_SITUATIONS)
            )
            rows = []
            for n in names:
                v = self.verify.get(n, {})
                rows.append({
                    "name": n,
                    "active": n in self.situations,
                    "seen": n in self.seen,
                    "action": v.get("action"),
                    "plan": v.get("plan"),
                    "norm": v.get("norm"),
                    "status": v.get("status"),
                    "ok": v.get("ok", False),
                    "effect": v.get("effect"),
                })
            return {
                "facts": dict(self.facts),
                "pos": self.pos,
                "speed_limit": self.speed_limit,
                "clamped": self.clamped,
                "nav": self.nav_text,
                "waypoints": WAYPOINTS,
                "verify": rows,
                "events": list(self.events)[-80:],
            }


def make_handler(node):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            b = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == "/api/state":
                self._send(200, json.dumps(node.snapshot()))
            elif self.path in ("/", "/index.html"):
                self._send(200, PAGE, "text/html; charset=utf-8")
            else:
                self._send(404, "{}")

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0) or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            if self.path == "/api/fact":
                node.set_fact(body.get("name"), body.get("value"), body.get("seconds"))
            elif self.path == "/api/goal":
                node.send_goal(body.get("waypoint"), body.get("x"), body.get("y"))
            elif self.path == "/api/cancel":
                node.cancel()
            self._send(200, "{}")

    return H


def main():
    rclpy.init()
    node = ControlPanel()
    port = int(os.environ.get("PANEL_PORT", "8080"))
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"Control panel at http://localhost:{port}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
