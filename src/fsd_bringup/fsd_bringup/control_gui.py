"""On-screen control + telemetry dashboard for the FSD autonomy stack.

A pygame "pit-wall" dashboard -- the modern equivalent of the original
path_planning1 pygame UI. Clickable buttons for every /as/* and /planning/*
command, a live status/telemetry readout (AS state + ASSI lamp, speed vs target,
mission, obstacle mode, cone counts), and mission tabs that RELAUNCH the sim for
that mode's own track (via SimLauncher) so each mode has its own cone dataset.

Run it standalone (it owns the sim lifecycle for mode switching):

    ros2 run fsd_bringup control_gui                 # attach + control; tabs relaunch a mode
    ros2 run fsd_bringup control_gui --mode trackdrive   # also launch trackdrive on start

Keys mirror control_panel: A G M F S C O X E R P D, 1-4 missions, Q quit.
Publishes through the shared CommandPublisher, so it stays in lock-step with the
keyboard control_panel.
"""

import math
import os
import sys
import threading

import pygame

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from my_custom_msgs.msg import ConeArray
from fsd_bringup.commands import CommandPublisher, MISSIONS, OBSTACLE_MODES
from fsd_bringup.sim_launcher import SimLauncher

# ── palette: greyscale only, no accent, no semantic colour ─────────────────
# The semantic names are kept so every call site still reads sensibly, but they
# all resolve to greys. NOTE: this deliberately removes the colour coding that
# made EMERGENCY findable at a glance; it stays distinguishable by size and
# border weight instead (see the estop rect and _button(filled=True)).
BG      = (24, 24, 24)
PANEL   = (44, 44, 44)
PANEL_HI = (64, 64, 64)
LINE    = (110, 110, 110)
TEXT    = (230, 230, 230)
MUTED   = (160, 160, 160)
DIM     = (110, 110, 110)
ACCENT  = (200, 200, 200)
GREEN   = (200, 200, 200)
AMBER   = (200, 200, 200)
RED     = (230, 230, 230)
BLUE    = (200, 200, 200)

GAUGE_MAX = 10.0   # m/s full-scale on the speed bar

# button -> (label, action method, semantic colour)
_BUTTONS = [
    ("ASMS", "toggle_asms", MUTED), ("GO", "go", GREEN),
    ("RACE", "race", ACCENT), ("END", "end", AMBER),
    ("STOP", "stop", MUTED), ("CONTINUE", "continue_", GREEN),
    ("PAUSE", "toggle_pause", AMBER), ("RESET", "reset", MUTED),
    ("OBSTACLE", "drop_obstacle", MUTED), ("CLEAR", "clear_obstacle", MUTED),
    ("OBS MODE", "cycle_obstacle_mode", MUTED),
]
_KEYMAP = {"a": "toggle_asms", "g": "go", "m": "race", "f": "end", "s": "stop",
           "c": "continue_", "o": "drop_obstacle", "x": "clear_obstacle",
           "e": "emergency", "r": "reset", "p": "toggle_pause",
           "d": "cycle_obstacle_mode"}


class ControlGuiNode(CommandPublisher):
    """CommandPublisher + the extra live telemetry the dashboard shows."""

    def __init__(self):
        super().__init__("control_gui")
        self.declare_parameter("odom_topic", "/odometry/wheels")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.speed = 0.0
        self.target = 0.0
        self.map_count = 0
        self.live_count = 0
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self._on_odom, 20)
        self.create_subscription(
            Twist, self.get_parameter("cmd_topic").value, self._on_cmd, 10)
        self.create_subscription(ConeArray, "/map/cones", self._on_map, 10)
        self.create_subscription(ConeArray, "/cones", self._on_live, 10)

    def _on_odom(self, m):
        v = m.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def _on_cmd(self, m):
        self.target = m.linear.x

    def _on_map(self, m):
        self.map_count = len(m.cones)

    def _on_live(self, m):
        self.live_count = len(m.cones)


class _Mock:
    """Duck-typed stand-in for the node, for --screenshot (no ROS needed)."""
    state = "AS Driving"; status = "RACING -- lap 3  (6.2 m/s)"
    sel_mission = "trackdrive"; obs_mode = "both"
    speed = 6.2; target = 7.0; map_count = 178; live_count = 11
    asms_on = True; paused = False

    def __getattr__(self, _):
        return lambda *a, **k: ""


def _assi(state, blink):
    """(colour, on) for the ASSI lamp given the AS state string."""
    s = state.lower()
    if "emergency" in s:
        return BLUE, blink
    if "finished" in s:
        return BLUE, True
    if "driving" in s:
        return AMBER, blink
    if "ready" in s:
        return AMBER, True
    return DIM, True


class Dashboard:
    def __init__(self, state, launcher, screenshot=False):
        self.s = state
        self.launcher = launcher
        self.switching = None       # mode name while a relaunch is in flight
        self.last_action = "ready"
        self.W, self.H = 860, 620
        pygame.init()
        pygame.display.set_caption("TOR27 control panel")
        self.screen = pygame.display.set_mode((self.W, self.H))
        self.clock = pygame.time.Clock()
        # default system font throughout -- no typeface pairing
        f = lambda sz, b=False: pygame.font.SysFont(None, sz, bold=b)
        self.h1 = f(30, True)
        self.h2 = f(20)
        self.lab = f(16)
        self.body = f(18)
        self.mono_big = f(56, True)
        self.mono = f(18)
        self.mono_s = f(16)
        self._layout()

    # ── layout: precompute clickable rects ────────────────────────────────
    def _layout(self):
        self.tabs = []
        names = ["acceleration", "skidpad", "autocross", "trackdrive"]
        tw = (self.W - 40 - 3 * 8) / 4
        for i, name in enumerate(names):
            r = pygame.Rect(20 + i * (tw + 8), 70, tw, 34)
            self.tabs.append((r, name))
        # button grid (4 cols) under the telemetry panels
        self.buttons = []
        gx, gy, cols, bw, bh, gap = 20, 300, 4, (self.W - 40 - 3 * 10) / 4, 42, 10
        for i, (label, meth, col) in enumerate(_BUTTONS):
            r = pygame.Rect(gx + (i % cols) * (bw + gap),
                            gy + (i // cols) * (bh + gap), bw, bh)
            self.buttons.append((r, label, meth, col))
        # full-width E-STOP
        self.estop = pygame.Rect(20, gy + 3 * (bh + gap) + 4, self.W - 40, 48)

    # ── event handling ────────────────────────────────────────────────────
    def _do(self, meth):
        res = getattr(self.s, meth)()
        if res:
            self.last_action = res

    def _switch_mode(self, name):
        self.s.sel_mission = name
        self.last_action = "MODE -> %s (relaunching)" % name
        if self.launcher is None:
            return
        self.switching = name
        def go():
            try:
                self.launcher.launch(name)
            finally:
                self.switching = None
        threading.Thread(target=go, daemon=True).start()

    def handle(self, ev):
        if ev.type == pygame.QUIT:
            return False
        if ev.type == pygame.KEYDOWN:
            k = pygame.key.name(ev.key).lower()
            if k in ("q", "escape"):
                return False
            if k in _KEYMAP:
                self._do(_KEYMAP[k])
            elif k in MISSIONS:
                self._switch_mode(MISSIONS[k])
        if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
            p = ev.pos
            for r, name in self.tabs:
                if r.collidepoint(p):
                    self._switch_mode(name)
            for r, label, meth, col in self.buttons:
                if r.collidepoint(p):
                    self._do(meth)
            if self.estop.collidepoint(p):
                self._do("emergency")
        return True

    # ── drawing helpers ───────────────────────────────────────────────────
    def _panel(self, r, title=None):
        pygame.draw.rect(self.screen, PANEL, r)
        pygame.draw.rect(self.screen, LINE, r, width=1)
        if title:
            self.screen.blit(self.lab.render(title, True, MUTED), (r.x + 14, r.y + 10))

    def _text(self, s, font, col, x, y, right=False, center=False):
        surf = font.render(s, True, col)
        rect = surf.get_rect()
        if right:
            rect.topright = (x, y)
        elif center:
            rect.midtop = (x, y)
        else:
            rect.topleft = (x, y)
        self.screen.blit(surf, rect)
        return rect

    def _pill(self, x, y, label, on, on_col=GREEN):
        txt = self.mono_s.render(label + (": on" if on else ": off"), True, TEXT)
        r = pygame.Rect(x, y, txt.get_width() + 16, 22)
        pygame.draw.rect(self.screen, LINE, r, width=1)
        self.screen.blit(txt, (x + 8, y + 4))
        return r.right

    def _button(self, r, label, col, hover, sub=None, filled=False, mouse=None):
        hovered = hover and r.collidepoint(mouse) if mouse else False
        fill = PANEL_HI if hovered else PANEL
        pygame.draw.rect(self.screen, fill, r)
        # filled = the emergency control: heavier border is the only emphasis
        pygame.draw.rect(self.screen, LINE, r, width=3 if filled else 1)
        surf = self.h2.render(label, True, TEXT)
        self.screen.blit(surf, surf.get_rect(center=(r.centerx, r.centery - (6 if sub else 0))))
        if sub:
            ss = self.mono_s.render(sub, True, MUTED)
            self.screen.blit(ss, ss.get_rect(center=(r.centerx, r.centery + 12)))

    # ── render one frame ──────────────────────────────────────────────────
    def render_once(self):
        s = self.s
        mouse = pygame.mouse.get_pos()
        blink = (pygame.time.get_ticks() // 450) % 2 == 0
        self.screen.fill(BG)

        # header
        self._text("TOR27 control panel", self.h1, TEXT, 20, 16)
        live = bool(s.map_count or s.live_count)
        self._text("sim: connected" if live else "sim: not connected",
                   self.mono_s, MUTED, self.W - 20, 24, right=True)
        pygame.draw.line(self.screen, LINE, (20, 58), (self.W - 20, 58), 1)

        # mission tabs (segmented)
        self._text("mode", self.lab, MUTED, 20, 54)
        for r, name in self.tabs:
            active = (name == s.sel_mission)
            pygame.draw.rect(self.screen, PANEL_HI if active else PANEL, r)
            pygame.draw.rect(self.screen, LINE, r, width=2 if active else 1)
            self._text(name, self.h2, TEXT if active else MUTED,
                       r.centerx, r.centery - 9, center=True)

        # ── AS panel ──
        asp = pygame.Rect(20, 120, 400, 164)
        self._panel(asp, "autonomous system")
        col, on = _assi(s.state, blink)
        cx, cy = asp.x + 34, asp.y + 66
        pygame.draw.circle(self.screen, TEXT if on else PANEL, (cx, cy), 16)
        pygame.draw.circle(self.screen, LINE, (cx, cy), 16, 1)
        self._text(s.state.replace("AS ", ""), self.h1, TEXT, asp.x + 70, asp.y + 44)
        self._text("as state", self.mono_s, MUTED, asp.x + 70, asp.y + 32)
        # pills
        px = self._pill(asp.x + 16, asp.y + 108, "ASMS", s.asms_on, GREEN)
        px = self._pill(px + 8, asp.y + 108, "PAUSE", s.paused, AMBER)
        self._text("mission", self.mono_s, MUTED, asp.x + 16, asp.y + 136)
        self._text(s.sel_mission, self.mono, TEXT, asp.x + 78, asp.y + 133)
        self._text("obstacle", self.mono_s, MUTED, asp.x + 210, asp.y + 136)
        self._text(s.obs_mode, self.mono, TEXT, asp.x + 280, asp.y + 133)

        # ── speed panel ──
        sp = pygame.Rect(432, 120, self.W - 432 - 20, 164)
        self._panel(sp, "speed")
        self._text("%.1f" % s.speed, self.mono_big, TEXT, sp.x + 20, sp.y + 34)
        self._text("m/s", self.body, MUTED, sp.x + 168, sp.y + 74)
        self._text("target %.1f" % s.target, self.mono, MUTED, sp.right - 16, sp.y + 40, right=True)
        # bar gauge
        gx, gy, gw, gh = sp.x + 20, sp.y + 118, sp.width - 40, 16
        pygame.draw.rect(self.screen, BG, (gx, gy, gw, gh))
        fillw = int(gw * max(0.0, min(1.0, s.speed / GAUGE_MAX)))
        if fillw > 0:
            pygame.draw.rect(self.screen, MUTED, (gx, gy, fillw, gh))
        tx = gx + int(gw * max(0.0, min(1.0, s.target / GAUGE_MAX)))
        pygame.draw.line(self.screen, TEXT, (tx, gy - 3), (tx, gy + gh + 3), 2)
        self._text("cones  map %d   live %d" % (s.map_count, s.live_count),
                   self.mono_s, MUTED, sp.x + 20, sp.y + 140)

        # ── controls ──
        self._text("controls", self.lab, MUTED, 20, 284)
        for r, label, meth, col in self.buttons:
            sub = None
            if meth == "cycle_obstacle_mode":
                sub = s.obs_mode
            if meth == "toggle_asms":
                sub = "on" if s.asms_on else "off"
            self._button(r, label, col, True, sub=sub, mouse=mouse)
        self._button(self.estop, "EMERGENCY (EBS)", RED, True, filled=True, mouse=mouse)

        # footer status
        pygame.draw.line(self.screen, LINE, (20, 566), (self.W - 20, 566), 1)
        self._text(s.status or "(waiting for planning status)", self.mono, TEXT, 20, 578)
        self._text("last: %s" % self.last_action, self.mono_s, MUTED, self.W - 20, 582, right=True)

        # switching overlay
        if self.switching:
            ov = pygame.Surface((self.W, self.H), pygame.SRCALPHA)
            ov.fill((24, 24, 24, 230))
            self.screen.blit(ov, (0, 0))
            self._text("switching to %s" % self.switching, self.h1, TEXT,
                       self.W // 2, self.H // 2 - 30, center=True)
            self._text("relaunching the simulator for this mode's track…",
                       self.body, MUTED, self.W // 2, self.H // 2 + 12, center=True)

    def run(self):
        running = True
        while running and rclpy.ok():
            for ev in pygame.event.get():
                running = self.handle(ev)
                if not running:
                    break
            self.render_once()
            pygame.display.flip()
            self.clock.tick(30)
        pygame.quit()


def main(args=None):
    argv = sys.argv[1:]
    if "--screenshot" in argv:
        path = argv[argv.index("--screenshot") + 1]
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        dash = Dashboard(_Mock(), launcher=None, screenshot=True)
        dash.render_once()
        pygame.image.save(dash.screen, path)
        print("screenshot ->", path)
        return

    rclpy.init(args=args)
    node = ControlGuiNode()
    launcher = SimLauncher(headless=True, render_mode="high", launch_rviz=True)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    if "--mode" in argv:
        mode = argv[argv.index("--mode") + 1]
        threading.Thread(target=lambda: launcher.launch(mode), daemon=True).start()
    try:
        Dashboard(node, launcher).run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
