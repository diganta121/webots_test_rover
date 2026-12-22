#!/usr/bin/env python3
"""Operator GUI for the laptop in your hand (Tkinter + rclpy, ROS 2 Jazzy). See ros/README.md and docs/ROS_GUI_PLAN.md.

    cd caterpillar_autonomy && source /opt/ros/jazzy/setup.bash && source .venv-ros/bin/activate
    python3 -m ros.gui                       # same ROS_DOMAIN_ID as the Jetson (config ros.domain_id unless exported)

What it does
  * Telemetry, throttled camera, map (pose, trail, LiDAR scan, obstacles, markers), problems and events.
  * Start / Stop / Retry, a drive pad + W A S D keys (1 pulse every 0.2 s while a key is held).
  * Software E-STOP (button, Space, Esc): sent at once and repeated until the rover confirms the latch. It is IN ADDITION to the
    physical battery cut-off, never a substitute. Release needs a deliberate confirmation.
  * Hands-free lock: "Declare autonomy attempt" starts the mission and locks every control except E-STOP and Stop; the GUI sends
    only heartbeats and telemetry reads while locked (touching controls zeroes an attempt, rules).
  * Declaration log: every attempt start / end, E-STOP and link event the rover recorded (also written on the rover:
    ros.declaration_log).
Closing the window does not stop a declared autonomy attempt (the rover keeps going without the GUI); it is held only if
ros.stop_mission_on_link_loss is true.
"""
import argparse
import io
import math
import os
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

try:
    from PIL import Image, ImageTk
except ImportError:                                         # the install script installs python3-pil and python3-pil.imagetk
    Image = ImageTk = None

from ros import gui_model as GM  # noqa: E402
from ros import messages as M  # noqa: E402
from ros.rosutil import QOS, apply_domain_id  # noqa: E402

COLORS = dict(green="#1f8a3b", amber="#c77d00", red="#b3261e", bg="#f3f3f3", sand="#e8dcc0")
KEY_RELEASE_DEBOUNCE_MS = 60                                # X11 sends release+press pairs while a key repeats


class GuiNode(Node):
    """ROS side of the GUI: heartbeat, commands, and the subscriptions that fill GuiState. Thread-safe through one lock."""

    def __init__(self, ros_cfg, state):
        super().__init__("caterpillar_gui")
        self.cfg, self.state = ros_cfg, state
        self.lock = threading.Lock()
        self._seq = 0
        self._hb_seq = 0
        ns = ros_cfg["namespace"]
        self.pub_cmd = self.create_publisher(String, M.topic(ns, M.TOPIC_COMMAND), QOS["command"])
        self.pub_hb = self.create_publisher(String, M.topic(ns, M.TOPIC_HEARTBEAT), QOS["heartbeat"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_TELEMETRY), self._on_tel, QOS["telemetry"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_WORLD), self._on_world, QOS["world"])
        self.create_subscription(CompressedImage, M.topic(ns, M.TOPIC_CAMERA), self._on_cam, QOS["camera"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_ACK), self._on_ack, QOS["ack"])
        self.create_timer(1.0 / float(ros_cfg["heartbeat_hz"]), self._heartbeat)
        self.create_timer(0.2, self._repeat_estop)
        self.create_timer(2.0, self._refresh_ros_graph)

    def _on_tel(self, m):
        with self.lock:
            self.state.on_telemetry(m.data, time.monotonic())

    def _on_world(self, m):
        with self.lock:
            self.state.on_world(m.data, time.monotonic())

    def _on_cam(self, m):
        with self.lock:
            self.state.on_camera(bytes(m.data), time.monotonic())

    def _on_ack(self, m):
        with self.lock:
            self.state.on_ack(m.data, time.monotonic())

    def _heartbeat(self):
        self._hb_seq += 1
        with self.lock:
            hf = self.state.hands_free
        self.pub_hb.publish(String(data=M.encode(M.build_heartbeat(self._hb_seq, time.time(), hf))))

    def _repeat_estop(self):
        with self.lock:
            want = self.state.estop_requested
        if want:
            self.send(M.CMD_ESTOP)

    def _refresh_ros_graph(self):
        try:
            topics = []
            for name, types in self.get_topic_names_and_types():
                pubs = self.get_publishers_info_by_topic(name)
                subs = self.get_subscriptions_info_by_topic(name)
                topics.append((name, types,
                               [(p.node_name, p.node_namespace) for p in pubs],
                               [(s.node_name, s.node_namespace) for s in subs]))
            graph = GM.ros_graph_snapshot(self.get_node_names_and_namespaces(), topics)
        except Exception as e:  # graph discovery must never interfere with teleop / E-STOP
            graph = {"nodes": [], "topics": [], "error": f"ROS graph query failed: {e}"}
        with self.lock:
            self.state.ros_graph = graph

    def send(self, cmd, **kw):
        self._seq += 1
        self.pub_cmd.publish(String(data=M.encode(dict(cmd=cmd, seq=self._seq, **kw))))
        return self._seq


class Gui:
    def __init__(self, root, node, state, ros_cfg):
        self.root, self.node, self.state, self.cfg = root, node, state, ros_cfg
        self.max_v, self.max_w = float(ros_cfg["drive_max_v"]), float(ros_cfg["drive_max_w"])
        self.pulse_s = float(ros_cfg["drive_pulse_s"])
        self.keys = set()
        self._release_jobs = {}
        self._shown_cam_t = None
        self._was_driving = False
        self._photo = None
        self._seen_declaration = None
        self._graph_snapshot = None
        self._graph_node_filter = None
        root.title("Caterpillar operator")
        root.configure(bg=COLORS["bg"])
        self._build()
        root.bind("<KeyPress>", self._key_down)
        root.bind("<KeyRelease>", self._key_up)
        root.bind("<space>", lambda e: self.estop())
        root.bind("<Escape>", lambda e: self.estop())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(100, self._refresh)
        self.root.after(200, self._drive_tick)

    # ------------------------------------------------------------------ layout
    def _build(self):
        top = tk.Frame(self.root, bg=COLORS["bg"])
        top.pack(fill="x", padx=6, pady=4)
        self.link_lbl = tk.Label(top, text="no telemetry", fg="white", bg=COLORS["red"], font=("TkDefaultFont", 11, "bold"), padx=8)
        self.link_lbl.pack(side="left")
        self.estop_btn = tk.Button(top, text="E-STOP (Space)", bg="#d32f2f", fg="white", activebackground="#9a0007",
                                   font=("TkDefaultFont", 16, "bold"), command=self.estop, padx=18)
        self.estop_btn.pack(side="right")
        self.release_btn = tk.Button(top, text="Release E-STOP", command=self.release_estop)
        self.release_btn.pack(side="right", padx=8)
        self.estop_lbl = tk.Label(top, text="", fg=COLORS["red"], bg=COLORS["bg"], font=("TkDefaultFont", 11, "bold"))
        self.estop_lbl.pack(side="right", padx=8)

        body = tk.Frame(self.root, bg=COLORS["bg"])
        body.pack(fill="both", expand=True, padx=6)
        left = tk.Frame(body, bg=COLORS["bg"])
        left.pack(side="left", fill="y")
        self.cam = tk.Label(left, text="no camera image", width=64, height=18, bg="#222", fg="#aaa")
        self.cam.pack()
        self.status = tk.Label(left, text="", justify="left", anchor="nw", bg=COLORS["bg"], wraplength=520, font=("TkFixedFont", 9))
        self.status.pack(fill="x", pady=4)
        ctl = tk.LabelFrame(left, text="Control", bg=COLORS["bg"])
        ctl.pack(fill="x", pady=4)
        self.buttons = []
        for text, fn in (("Start", lambda: self.node.send(M.CMD_START)), ("Stop", lambda: self.node.send(M.CMD_STOP)),
                         ("Retry", lambda: self.node.send(M.CMD_RETRY))):
            b = tk.Button(ctl, text=text, width=8, command=fn)
            b.pack(side="left", padx=3, pady=3)
            self.buttons.append((text, b))
        self.pad_speed = tk.Scale(ctl, from_=0.1, to=1.0, resolution=0.1, orient="horizontal", label="pad speed", length=110, bg=COLORS["bg"])
        self.pad_speed.set(0.5)
        self.pad_speed.pack(side="right")
        pad = tk.Frame(ctl, bg=COLORS["bg"])
        pad.pack(side="right", padx=8)
        self.pad_btns = []
        for text, direction, r, c in (("^", "fwd", 0, 1), ("<", "left", 1, 0), ("o", "stop", 1, 1), (">", "right", 1, 2), ("v", "back", 2, 1)):
            b = tk.Button(pad, text=text, width=3)
            b.grid(row=r, column=c)
            b.bind("<ButtonPress-1>", lambda e, d=direction: self._pad_press(d))
            b.bind("<ButtonRelease-1>", lambda e: self._pad_release())
            self.pad_btns.append(b)
        att = tk.LabelFrame(left, text="Autonomy attempt (hands-free lock)", bg=COLORS["bg"])
        att.pack(fill="x", pady=4)
        self.att_btn = tk.Button(att, text="Declare autonomy attempt + start", command=self.declare_attempt)
        self.att_btn.pack(side="left", padx=3, pady=3)
        self.att_end_btn = tk.Button(att, text="End declared attempt", command=lambda: self.node.send(M.CMD_ATTEMPT_END))
        self.att_end_btn.pack(side="left", padx=3)
        self.att_lbl = tk.Label(att, text="", bg=COLORS["bg"])
        self.att_lbl.pack(side="left", padx=6)

        right = tk.Frame(body, bg=COLORS["bg"])
        right.pack(side="left", fill="both", expand=True, padx=6)
        self.map = tk.Canvas(right, width=560, height=330, bg=COLORS["sand"], highlightthickness=1)
        self.map.pack(fill="both", expand=True)
        nb = ttk.Notebook(right)
        nb.pack(fill="both", expand=True, pady=4)
        self.log = ScrolledText(nb, height=10, state="disabled", font=("TkFixedFont", 9))
        self.problems = ScrolledText(nb, height=10, state="disabled", font=("TkFixedFont", 9))
        graph = tk.Frame(nb, bg=COLORS["bg"])
        self.graph_status = tk.Label(graph, text="Discovering ROS graph…", bg=COLORS["bg"], anchor="w")
        self.graph_status.pack(fill="x", padx=4, pady=(4, 2))
        split = ttk.Panedwindow(graph, orient="horizontal")
        split.pack(fill="both", expand=True, padx=4, pady=4)
        nodes_frame = ttk.Labelframe(split, text="Nodes")
        topics_frame = ttk.Labelframe(split, text="Topics (select a node to filter)")
        split.add(nodes_frame, weight=1)
        split.add(topics_frame, weight=3)
        self.graph_nodes = ttk.Treeview(nodes_frame, columns=("node",), show="headings", selectmode="browse")
        self.graph_nodes.heading("node", text="Node name")
        self.graph_nodes.column("node", width=210, stretch=True)
        self.graph_nodes.pack(fill="both", expand=True)
        self.graph_nodes.bind("<<TreeviewSelect>>", self._graph_node_selected)
        self.graph_topics = ttk.Treeview(topics_frame, columns=("topic", "type", "publishers", "subscribers"), show="headings")
        for col, title, width in (("topic", "Topic", 190), ("type", "Type", 210), ("publishers", "Publishers", 150), ("subscribers", "Subscribers", 150)):
            self.graph_topics.heading(col, text=title)
            self.graph_topics.column(col, width=width, stretch=True)
        self.graph_topics.pack(fill="both", expand=True)
        nb.add(self.log, text="Log / declarations")
        nb.add(self.problems, text="Problems / events")
        nb.add(graph, text="ROS graph")

    # ------------------------------------------------------------------ actions
    def estop(self):
        """Always available. Sent now and repeated by the node until the wrapper says it is latched."""
        with self.node.lock:
            self.state.estop_requested = True
        self.node.send(M.CMD_ESTOP)
        self._log("E-STOP sent")

    def release_estop(self):
        if not messagebox.askyesno("Release E-STOP", "Release the SOFTWARE E-STOP?\n\nIs the rover safe to move? (The physical cut-off is separate.)"):
            return
        self.node.send(M.CMD_CLEAR_ESTOP, confirm=True)

    def declare_attempt(self):
        if not messagebox.askyesno("Declare autonomy attempt",
                                   "Start the mission and lock ALL controls except E-STOP / Stop?\n\nThe attempt is recorded with a timestamp."):
            return
        with self.node.lock:
            self.state.declare(time.monotonic())              # the lock starts now; the wrapper confirms in telemetry
        self.node.send(M.CMD_ATTEMPT_START)

    def _locked(self):
        with self.node.lock:
            return self.state.hands_free or self.state.attempt_active()

    # ------------------------------------------------------------------ drive input
    def _key_down(self, e):
        k = e.keysym.lower()
        if k in self._release_jobs:
            self.root.after_cancel(self._release_jobs.pop(k))
        if not self._locked():
            self.keys.add(k)

    def _key_up(self, e):
        k = e.keysym.lower()
        self._release_jobs[k] = self.root.after(KEY_RELEASE_DEBOUNCE_MS, lambda: (self.keys.discard(k), self._release_jobs.pop(k, None)))

    def _pad_press(self, direction):
        if not self._locked():
            self.keys = {"__pad__:" + direction}

    def _pad_release(self):
        self.keys = {k for k in self.keys if not k.startswith("__pad__")}      # the next drive tick sends the stop pulse

    def _drive_tick(self):
        self.root.after(200, self._drive_tick)
        if self._locked():
            self._was_driving = False
            return                                              # hands-free: publish no control input at all
        if not self.keys:
            if self._was_driving:                               # keys released: stop at once, do not wait for the pulse to expire
                self._was_driving = False
                self.node.send(M.CMD_DRIVE, v=0.0, w=0.0, sec=0.05)
            return
        pad = next((k for k in self.keys if k.startswith("__pad__")), None)
        if pad:
            v, w = GM.pad_drive(pad.split(":", 1)[1], self.pad_speed.get(), self.max_v, self.max_w)
        else:
            v, w = GM.drive_from_keys(self.keys, self.max_v, self.max_w)
        if v or w:
            self._was_driving = True
            self.node.send(M.CMD_DRIVE, v=v, w=w, sec=self.pulse_s)

    # ------------------------------------------------------------------ refresh
    def _refresh(self):
        if not rclpy.ok():                      # Ctrl+C / `stop`: rclpy takes the signal and shuts ROS down, Tk would stay open for ever
            self.root.destroy()
            return
        self.root.after(200, self._refresh)
        now = time.monotonic()
        with self.node.lock:
            st = self.state
            tel, world, cam_t, cam = st.tel, st.world, st.t_cam, st.camera
            text, colour = GM.link_text(st, now)
            connected = st.connected(now)
            latched = st.estop_latched()
            if st.sync_hands_free(now):
                self._log("hands-free lock released")
            locked = st.hands_free or st.attempt_active()
            acks = st.new_acks()
            rx = st.rx_kbps(now)
            ros_graph = st.ros_graph
        self.link_lbl.config(text=text + f"  | rx {rx:.0f} kbps", bg=COLORS[colour])
        self.estop_lbl.config(text="E-STOP LATCHED" if latched else "")
        self.release_btn.config(state="normal" if latched else "disabled")
        ctl_state = "disabled" if (locked or latched or not connected) else "normal"
        for name, b in self.buttons:
            b.config(state="normal" if (name == "Stop" and connected and not latched) else ctl_state)
        for b in self.pad_btns:
            b.config(state=ctl_state)
        self.att_btn.config(state="disabled" if (locked or latched or not connected) else "normal")
        self.att_end_btn.config(state="normal" if locked and connected else "disabled")
        g = (tel or {}).get("guard") or {}
        self.att_lbl.config(text=(f"ATTEMPT ACTIVE {g.get('attempt_s')} s - controls locked" if g.get("attempt_active") else ""),
                            fg=COLORS["red"])
        self.status.config(text=GM.status_text(tel) if connected else "no live telemetry")
        self._draw_camera(cam, cam_t, connected)
        self._draw_map(world, tel if connected else None)
        self._update_log(tel, acks)
        self._update_ros_graph(ros_graph)

    def _graph_node_selected(self, _event=None):
        selected = self.graph_nodes.selection()
        self._graph_node_filter = selected[0] if selected else None
        self._draw_graph_topics()

    def _update_ros_graph(self, graph):
        if graph == self._graph_snapshot:
            return
        if self._graph_node_filter not in (graph.get("nodes") or []):
            self._graph_node_filter = None
        self._graph_snapshot = graph
        self.graph_status.config(text=(graph.get("error") or
                                       f"{len(graph.get('nodes') or [])} nodes, {len(graph.get('topics') or [])} topics  ·  refreshes every 2 s"))
        for item in self.graph_nodes.get_children():
            self.graph_nodes.delete(item)
        for node_name in graph.get("nodes") or []:
            self.graph_nodes.insert("", "end", iid=node_name, values=(node_name,))
        if self._graph_node_filter:
            self.graph_nodes.selection_set(self._graph_node_filter)
        self._draw_graph_topics()

    def _draw_graph_topics(self):
        graph = self._graph_snapshot or {}
        for item in self.graph_topics.get_children():
            self.graph_topics.delete(item)
        selected = self._graph_node_filter
        for index, row in enumerate(graph.get("topics") or []):
            pubs, subs = row.get("publishers") or [], row.get("subscribers") or []
            if selected and selected not in pubs and selected not in subs:
                continue
            iid = f"topic-{index}"
            self.graph_topics.insert("", "end", iid=iid, values=(row.get("name", ""), row.get("type", ""),
                                                                    ", ".join(pubs), ", ".join(subs)))

    def _draw_camera(self, data, t, connected):
        if Image is None:
            self.cam.config(text="install Pillow (python3-pil.imagetk) to see the camera")
            return
        if not connected or data is None:
            return
        if t == self._shown_cam_t:
            return
        self._shown_cam_t = t
        try:
            self._photo = ImageTk.PhotoImage(Image.open(io.BytesIO(data)))
            self.cam.config(image=self._photo, text="", width=self._photo.width(), height=self._photo.height())
        except Exception as e:                                   # a corrupt frame must not stop the GUI
            self.cam.config(text=f"bad camera frame: {e}")

    def _draw_map(self, world, tel):
        c = self.map
        c.delete("all")
        if not world:
            c.create_text(20, 20, anchor="nw", text="no map yet")
            return
        cw, ch = c.winfo_width(), c.winfo_height()
        s, ox, oy = GM.fit_map(world.get("W", 9.0), world.get("H", 5.0), cw, ch)

        def P(x, y):
            return GM.to_px(x, y, s, ox, oy)
        c.create_rectangle(*P(0, 0), *P(world.get("W", 9.0), world.get("H", 5.0)), outline="#555", width=2)
        for z in (world.get("zones") or {}).values():
            c.create_rectangle(*P(z["x"], z["y"]), *P(z["x"] + z["w"], z["y"] + z["h"]), outline=z.get("color", "#777"), dash=(3, 3))
            c.create_text(*P(z["x"] + 0.05, z["y"] + 0.05), anchor="nw", text=z.get("label", ""), fill="#555", font=("TkDefaultFont", 8))
        for o in world.get("obstacles") or []:
            x0, y0 = P(o["x"] - o["r"], o["y"] - o["r"])
            x1, y1 = P(o["x"] + o["r"], o["y"] + o["r"])
            c.create_oval(x0, y0, x1, y1, fill="#9a9a9a" if o.get("kind") == "rock" else "#444", outline="")
        for mid, m in (world.get("markers") or {}).items():
            x, y = P(m["x"], m["y"])
            dx, dy = GM.heading_vec(m.get("facing_deg", 0.0))
            c.create_rectangle(x - 4, y - 4, x + 4, y + 4, fill="#222")
            c.create_line(x, y, x + dx * 14, y + dy * 14, fill="#222")
            c.create_text(x + 6, y - 10, text=str(mid), anchor="w")
        for pts, colour in ((world.get("scan"), "#d33"), (world.get("grid"), "#777")):
            for p in pts or []:
                x, y = P(p[0], p[1])
                c.create_oval(x - 1, y - 1, x + 1, y + 1, fill=colour, outline="")
        tr = world.get("trail") or []
        if len(tr) > 1:
            c.create_line(*[v for p in tr for v in P(p[0], p[1])], fill="#06c")
        tg = world.get("target")
        if tg:
            x, y = P(tg["x"], tg["y"])
            c.create_oval(x - 6, y - 6, x + 6, y + 6, outline="#c0392b", width=2)
        try:                                                     # position-error ellipse (95 %), display only, under the robot
            err = ((tel or {}).get("pose") or {}).get("err") or {}
            lvl = err.get("level")
            a, b, th = float(err["a"]), float(err["b"]), float(err["th"])
            rob = world.get("robot") or {}
            cx, cy = float(rob["x"]), float(rob["y"])
            if lvl in ("green", "amber", "red") and a > 0 and b > 0 and all(math.isfinite(v) for v in (a, b, th, cx, cy)):
                ct, st = math.cos(th), math.sin(th)
                pts = []
                for i in range(36):
                    u = 2 * math.pi * i / 36
                    ex = a * math.cos(u) * ct - b * math.sin(u) * st       # internal frame (y up)
                    ey = a * math.cos(u) * st + b * math.sin(u) * ct
                    pts.extend(P(cx + ex, cy - ey))                        # display frame (y down)
                c.create_polygon(*pts, fill=COLORS[lvl], outline=COLORS[lvl], width=2, stipple="gray25")
        except (TypeError, ValueError, KeyError, AttributeError):
            pass
        r = world.get("robot")
        if r:
            x, y = P(r["x"], r["y"])
            dx, dy = GM.heading_vec(r.get("heading_deg", 0.0))
            c.create_oval(x - 7, y - 7, x + 7, y + 7, fill="#f5b700", outline="#222")
            c.create_line(x, y, x + dx * 18, y + dy * 18, fill="#222", width=3)

    def _update_log(self, tel, acks):
        last = ((tel or {}).get("guard") or {}).get("last")
        if last and last != self._seen_declaration:
            self._seen_declaration = last
            self._log(f"DECLARATION {last.get('kind')} t={last.get('t')} {last.get('detail')}")
        for a in acks:
            if not a.get("accepted"):
                self._log(f"refused {a.get('cmd')}: {a.get('reason')}")
        if tel:
            self._set_text(self.problems, "\n".join(["PROBLEMS:"] + (tel.get("problems") or ["none"]) + ["", "EVENTS:"] + (tel.get("events") or [])))

    def _set_text(self, widget, text):
        widget.config(state="normal")
        widget.delete("1.0", "end")
        widget.insert("end", text)
        widget.config(state="disabled")

    def _log(self, line):
        self.log.config(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S ") + line + "\n")
        self.log.see("end")
        self.log.config(state="disabled")

    def close(self):
        if self._locked() and not messagebox.askyesno("Close", "An autonomy attempt is declared. Closing the GUI does NOT stop it. Close anyway?"):
            return
        self.root.destroy()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None, help="robot.yaml with the ros: section (default: the one next to this package)")
    ap.add_argument("--namespace", default=None)
    ap.add_argument("--domain-id", type=int, default=None)
    args = ap.parse_args(argv)
    ros_cfg = M.load_ros_config(args.config)
    if args.namespace:
        ros_cfg["namespace"] = args.namespace
    if args.domain_id is not None:
        os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
    domain = apply_domain_id(ros_cfg)
    rclpy.init()
    state = GM.GuiState(stale_s=2.0 * float(ros_cfg["link_timeout_s"]))
    node = GuiNode(ros_cfg, state)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True, name="rclpy-spin")
    spin.start()
    root = tk.Tk()
    Gui(root, node, state, ros_cfg)
    node.get_logger().info(f"GUI up on {ros_cfg['namespace']}, ROS_DOMAIN_ID {domain}")
    try:
        root.mainloop()
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
