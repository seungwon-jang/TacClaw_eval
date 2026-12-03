"""Local Tk dashboard for the evaluation runtime."""

import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog

import cv2
import numpy as np
from PIL import Image, ImageTk

from .contracts import pin_current_thread


BG = "#101823"
PANEL = "#192535"
VIEWPORT = "#101a27"
TEXT = "#eaf1f8"
MUTED = "#acbcd0"
ACCENT = "#80dfca"
BLUE = "#a4caff"
AMBER = "#ffcf8c"
RED = "#ffa4aa"
EDGE = "#34485e"
FLOW_MAX = 1.0
POLICY_BUSY_PHASES = {"loading", "selecting", "running", "homing", "homing-gripper"}

STREAMS = {
    "camera": ("Wrist RGB", "RGB"),
    "left": ("Left tactile", "Flow magnitude · fixed 0–1"),
    "right": ("Right tactile", "Flow magnitude · fixed 0–1"),
}
LANES = {"camera": "Wrist", "left": "Left pad", "right": "Right pad",
         "arm": "Franka", "gripper": "Gripper"}
LATENCY = {
    "inference_ms": "Inference", "sensor_age_ms": "Sensor age",
    "sensor_skew_ms": "Exposure skew", "state_skew_ms": "State pairing",
    "result_age_ms": "Result age", "schedule_late_ms": "Schedule delay",
    "command_period_ms": "Command period",
}
CONFIRM = {
    "start": (
        "Start live policy?",
        "The policy will send motion commands to the real Franka arm and gripper. "
        "Check the instruction, clear the workspace, and stay near the hardware stop.",
        "Start live policy",
    ),
    "home": (
        "Send native Home?",
        "The real Franka arm will move to the configured native Home. "
        "After the controller admits Home, software Stop cannot cancel that move. "
        "Clear the workspace and stay near the hardware stop.",
        "Send native Home",
    ),
    "home-gripper": (
        "Home the real gripper?",
        "The SDK changes motor torque and moves the jaws closed and open to find their reference. "
        "Clear the full jaw travel. After the SDK accepts the request, software Stop cannot recall the motion.",
        "Home gripper",
    ),
}


def _age(now_ns, sample_ns):
    if sample_ns is None:
        return "—"
    return f"{max(0, now_ns - sample_ns) / 1_000_000:.0f} ms"


def _force_text(force):
    if force is None:
        return "Force / torque unavailable"
    fx, fy, fz, tx, ty, tz = force
    return (f"Force   {fx:+.2f}  {fy:+.2f}  {fz:+.2f}\n"
            f"Torque {tx:+.2f}  {ty:+.2f}  {tz:+.2f}")


def _measurements(view, now_ns):
    arm, gripper = view.arm, view.gripper
    if arm is None:
        arm_text = "Waiting for measured arm state"
    else:
        x, y, z, rx, ry, rz = arm.pose6
        values = tuple(f"{joint:+.2f}" for joint in arm.joints)
        arm_text = (
            f"XYZ  (m)   {x:+.3f}  {y:+.3f}  {z:+.3f}\n"
            f"Rot  (rad) {rx:+.3f}  {ry:+.3f}  {rz:+.3f}\n"
            f"J1–4 (rad) {'  '.join(values[:4])}\n"
            f"J5–7 (rad) {'  '.join(values[4:])}\n"
            f"Mode {arm.mode}  ·  {_age(now_ns, arm.received_ns)} ago\n"
            f"RT success {arm.success_rate:.1%}  ·  Reflexes {arm.reflex_count}"
        )
    if gripper is None:
        gripper_text = "Waiting for measured gripper state"
    else:
        width = "Uncalibrated" if gripper.width_m is None else f"{gripper.width_m * 1_000:.1f} mm"
        position = ("Encoder counts" if gripper.position_unit == "encoder_counts" else "SDK position (0–1000)")
        gripper_text = (f"Width {width}  ·  {position} {gripper.raw_position}\n"
                        f"Updated {_age(now_ns, gripper.received_ns)} ago")
    return arm_text, gripper_text


def _lane_text(role, status, now_ns):
    label = LANES[role]
    if status is None:
        return f"{label}  ·  Waiting", ""
    headline = (f"{label}  ·  {status.state.capitalize()}  ·  "
                f"{_age(now_ns, status.sample_ns)}  ·  Retries {status.retries}")
    return headline, status.detail


def _latency_text(stats):
    lines = ["p50 / p95 in ms"]
    for key, label in LATENCY.items():
        metric = stats.get(key, {})
        values = f"{metric['p50']:.2f} / {metric['p95']:.2f}" if metric.get("n") else "—"
        lines.append(f"{label:<15} {values}")
    lines.append("")
    lines.append(f"Submitted {stats.get('submitted', 0)}  ·  Expired {stats.get('expired', 0)}")
    lines.append(f"Discarded {stats.get('discarded', 0)}  ·  Faults {stats.get('faults', 0)}")
    return "\n".join(lines)


def _sensor_text(stats):
    def milliseconds(value):
        return "—" if value is None else f"{value / 1_000_000:.1f}"

    lanes = stats.get("sensors", {})
    if not lanes:
        return "Waiting for sensor timing"
    lines = []
    for stream, label in LANES.items():
        if stream not in lanes:
            continue
        lane = lanes[stream]
        read = lane.get("read", {})
        decode = lane.get("decode", {})
        lines.append(f"{label:<9} {milliseconds(lane.get('age_ns')):>6} ms old"
                     f"  ·  read {milliseconds(read.get('p95_ns'))} ms p95"
                     f"  ·  decode {milliseconds(decode.get('p95_ns'))} ms p95")
        lines.append(f"          Lost {lane.get('lost', 0)}  ·  Replaced {lane.get('overwritten', 0)}"
                     f"  ·  Discarded {lane.get('discarded', 0)}")
    skew = lanes.get("camera", {}).get("bundle_skew_ns")
    lines.append(f"Current exposure skew  {milliseconds(skew)} ms")
    return "\n".join(lines)


def _diagnostic_text(view):
    def quantiles(lane, prefix):
        values = lane.get(f"{prefix}_p50_ms"), lane.get(f"{prefix}_p95_ms")
        return " / ".join("—" if value is None else f"{value:.2f}" for value in values)

    lines = ["Sensor timing", _sensor_text(view.stats)]
    devices = view.stats.get("devices", {})
    if devices:
        lines.extend(("", "Device command timing (p50 / p95 in ms)"))
    for role, lane in devices.items():
        lines.append(f"{LANES[role]:<9} Queue {quantiles(lane, 'queue')}  ·  Send {quantiles(lane, 'send')}")
        lines.append(f"          Sent {lane.get('sent', 0)}  ·  Expired {lane.get('expired', 0)}"
                     f"  ·  Rejected {lane.get('rejected', 0)}  ·  Replaced {lane.get('superseded', 0)}")
    errors = [f"{LANES[role]}  ·  {status.detail}" for role, status in view.statuses.items()
              if role in LANES and status.detail]
    if errors:
        lines.extend(("", "Connection details", *errors))
    return "\n".join(lines)


def _controls(view, prompt):
    if view is None:
        return {"deploy": False, "start": False, "stop": True, "home": False, "home-gripper": False,
                "recover-arm": False, "recover-gripper": False}
    return {"deploy": view.phase not in POLICY_BUSY_PHASES,
            "start": view.can_start and bool(prompt.strip()), "stop": True,
            "home": view.can_home, "home-gripper": view.can_home_gripper,
            "recover-arm": view.phase not in {"homing", "homing-gripper"},
            "recover-gripper": view.phase not in {"homing", "homing-gripper"}}


def _can_choose_checkpoint(view):
    return (view is not None and view.can_choose_checkpoint
            and view.phase not in POLICY_BUSY_PHASES)


def _checkpoint_display(view):
    selection = view.checkpoint or "No checkpoint selected"
    note = view.checkpoint_note
    if not note:
        if _can_choose_checkpoint(view):
            note = "Choose an OpenPI checkpoint directory, then use Deploy to validate it."
        elif view.phase in POLICY_BUSY_PHASES:
            note = "Checkpoint selection is paused while an operation is in progress."
        elif view.checkpoint:
            note = "Policy source configured for this session."
        else:
            note = "Local checkpoint selection is unavailable in this session."
    return selection, note


def _checkpoint_initial_dir(selection):
    if not selection:
        return None
    try:
        candidate = Path(selection).expanduser()
        if (candidate.is_absolute() or len(candidate.parts) > 1) and candidate.is_dir():
            return str(candidate)
    except (OSError, RuntimeError, ValueError):
        pass
    return None


def _preview_rgb(frame, size):
    width, height = size
    source_h, source_w = frame.data.shape[:2]
    scale = min(width / source_w, height / source_h, 1.0)
    size = max(1, round(source_w * scale)), max(1, round(source_h * scale))
    if frame.stream == "camera":
        return cv2.resize(frame.data, size, interpolation=cv2.INTER_AREA) if scale < 1 else frame.data
    flow = cv2.resize(frame.data, size, interpolation=cv2.INTER_NEAREST) if scale < 1 else frame.data
    magnitude = cv2.magnitude(flow[..., 0], flow[..., 1])
    indices = np.rint(np.clip(magnitude / FLOW_MAX, 0, 1) * 255).astype(np.uint8)
    return cv2.cvtColor(cv2.applyColorMap(indices, cv2.COLORMAP_MAGMA), cv2.COLOR_BGR2RGB)


def _frame_key(frame, size):
    if frame is None:
        return None
    return frame.boot_id, frame.exposure_ns, frame.received_ns, size


def _label(parent, text="", *, bg=PANEL, fg=TEXT, size=10, bold=False, mono=False):
    font = "DejaVu Sans Mono" if mono else "DejaVu Sans"
    return tk.Label(parent, text=text, bg=bg, fg=fg, anchor="w", justify="left",
                    font=(font, size, "bold" if bold else "normal"))


def _text(widget, text, fg=None):
    if widget.cget("text") != text:
        widget.configure(text=text)
    if fg is not None and widget.cget("fg") != fg:
        widget.configure(fg=fg)


def _button(parent, text, command, *, bg=EDGE, fg=TEXT):
    return tk.Button(parent, text=text, command=command, bg=bg, fg=fg, disabledforeground=MUTED,
                     activebackground=fg, activeforeground=bg, relief="flat", padx=12, pady=6,
                     font=("DejaVu Sans", 10, "bold"), highlightthickness=1,
                     highlightbackground=bg, highlightcolor=BLUE, takefocus=True)


def _card(parent, title, *, row, column, weight=1):
    panel = tk.Frame(parent, bg=PANEL, padx=10, pady=8,
                     highlightthickness=1, highlightbackground=EDGE)
    panel.grid(row=row, column=column, sticky="nsew", padx=4, pady=4)
    parent.columnconfigure(column, weight=weight)
    _label(panel, title, size=12, bold=True).pack(fill="x", pady=(0, 4))
    return panel


class _Preview:
    def __init__(self, parent, stream, title, hint, column):
        panel = _card(parent, title, row=0, column=column)
        self.canvas = tk.Canvas(panel, bg=VIEWPORT, height=140, width=140, highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.image = self.canvas.create_image(0, 0)
        self.placeholder = self.canvas.create_text(0, 0, fill=MUTED, text="Waiting for stream")
        _label(panel, hint, fg=MUTED).pack(fill="x", pady=(5, 0))
        self.age = _label(panel, fg=ACCENT)
        self.age.pack(fill="x")
        self.force = None
        if stream != "camera":
            self.force = _label(panel, fg=MUTED, mono=True, size=9)
            self.force.configure(height=2)
            self.force.pack(fill="x")
        else:
            spacer = _label(panel, "", mono=True, size=9)
            spacer.configure(height=2)
            spacer.pack(fill="x")
        self.photo = None
        self.key = None
        self.size = None

    def update(self, frame, now_ns):
        size = self.canvas.winfo_width(), self.canvas.winfo_height()
        if size != self.size:
            self.size = size
            center = size[0] // 2, size[1] // 2
            self.canvas.coords(self.image, *center)
            self.canvas.coords(self.placeholder, *center)
        key = _frame_key(frame, size)
        if key != self.key:
            self.key = key
            if frame is None:
                self.canvas.itemconfigure(self.image, image="")
                self.canvas.itemconfigure(self.placeholder, state="normal")
                self.photo = None
            else:
                self.photo = ImageTk.PhotoImage(Image.fromarray(_preview_rgb(frame, size)), master=self.canvas)
                self.canvas.itemconfigure(self.image, image=self.photo)
                self.canvas.itemconfigure(self.placeholder, state="hidden")
        sequence = "—" if frame is None or frame.sequence is None else str(frame.sequence)
        age = _age(now_ns, frame.received_ns if frame is not None else None)
        _text(self.age, f"Received {age}  ·  Frame {sequence}")
        if self.force is not None:
            _text(self.force, _force_text(frame.force if frame is not None else None))


class _Desktop:
    def __init__(self, root, runtime, prompt, ui_hz):
        self.root = root
        self.runtime = runtime
        self.interval_ms = max(1, round(1_000 / ui_hz))
        self.view = None
        self.dialog = None
        self.diagnostics = None
        self._choosing_checkpoint = False
        self.closed = False
        self.timer = None
        self.root.title("TacClaw Eval")
        self.root.configure(bg=BG)
        width = min(1260, root.winfo_screenwidth() - 48)
        height = min(835, root.winfo_screenheight() - 80)
        root.geometry(f"{max(860, width)}x{max(665, height)}")
        root.minsize(860, 665)

        outer = tk.Frame(root, bg=BG, padx=14, pady=10)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(3, weight=1)

        header = tk.Frame(outer, bg=BG)
        header.grid(row=0, column=0, sticky="ew", padx=4)
        _label(header, "TacClaw Eval", bg=BG, size=23, bold=True).pack(side="left")
        self.mode = _label(header, bg=BG, fg=BLUE, size=11, bold=True)
        self.mode.pack(side="right")
        self.notice = _label(outer, bg=BG, fg=AMBER)
        self.notice.grid(row=1, column=0, sticky="ew", padx=4, pady=(2, 7))
        self.notice.bind("<Configure>", lambda event: self.notice.configure(wraplength=event.width))

        controls = _card(outer, "Policy & motion", row=2, column=0)
        checkpoint_row = tk.Frame(controls, bg=PANEL)
        checkpoint_row.pack(fill="x")
        _label(checkpoint_row, "Checkpoint", fg=MUTED).pack(side="left", padx=(0, 8))
        self.checkpoint_value = tk.StringVar(root, value="No checkpoint selected")
        checkpoint_path = tk.Entry(
            checkpoint_row, textvariable=self.checkpoint_value, readonlybackground=VIEWPORT,
            fg=TEXT, relief="flat", highlightthickness=1, highlightbackground=EDGE,
            highlightcolor=BLUE, state="readonly",
        )
        checkpoint_path.pack(side="left", fill="x", ipady=5, expand=True)
        self.checkpoint_button = _button(checkpoint_row, "Choose checkpoint…", self.choose_checkpoint)
        self.checkpoint_button.pack(side="left", padx=(7, 0))
        self.checkpoint_note = _label(controls, fg=MUTED, size=9)
        self.checkpoint_note.pack(fill="x", pady=(2, 5))
        self.checkpoint_note.bind(
            "<Configure>", lambda event: self.checkpoint_note.configure(wraplength=event.width)
        )
        prompt_row = tk.Frame(controls, bg=PANEL)
        prompt_row.pack(fill="x", pady=(0, 6))
        _label(prompt_row, "Instruction", fg=MUTED).pack(side="left", padx=(0, 8))
        self.prompt = tk.StringVar(root, value=prompt)
        entry = tk.Entry(prompt_row, textvariable=self.prompt, bg=VIEWPORT, fg=TEXT,
                         insertbackground=TEXT, relief="flat", highlightthickness=1,
                         highlightbackground=EDGE, highlightcolor=BLUE)
        entry.pack(side="left", fill="x", ipady=5, expand=True)
        buttons = tk.Frame(controls, bg=PANEL)
        buttons.pack(fill="x")
        self.buttons = {}
        for command, name, color, foreground in (
            ("deploy", "Deploy", EDGE, TEXT), ("start", "Start", ACCENT, VIEWPORT),
            ("stop", "Stop (F8)", RED, VIEWPORT), ("home", "Home arm", EDGE, TEXT),
            ("home-gripper", "Home gripper", EDGE, TEXT),
            ("recover-arm", "Reconnect Franka", EDGE, TEXT),
            ("recover-gripper", "Reconnect Gripper", EDGE, TEXT),
        ):
            button = _button(buttons, name, lambda cmd=command: self.act(cmd), bg=color, fg=foreground)
            side = "right" if command.startswith("recover-") else "left"
            button.pack(side=side, padx=(0, 6))
            self.buttons[command] = button

        previews = tk.Frame(outer, bg=BG)
        previews.grid(row=3, column=0, sticky="nsew")
        previews.rowconfigure(0, weight=1)
        self.previews = {stream: _Preview(previews, stream, title, hint, column)
                         for column, (stream, (title, hint)) in enumerate(STREAMS.items())}

        telemetry = tk.Frame(outer, bg=BG)
        telemetry.grid(row=4, column=0, sticky="ew")
        motion = _card(telemetry, "Measured state", row=0, column=0)
        _label(motion, "Franka TCP · base frame", fg=ACCENT, bold=True).pack(fill="x")
        self.arm = _label(motion, mono=True, size=9)
        self.arm.configure(height=6)
        self.arm.pack(fill="x", pady=(2, 6))
        _label(motion, "Gripper", fg=ACCENT, bold=True).pack(fill="x")
        self.gripper = _label(motion, mono=True, size=9)
        self.gripper.configure(height=2)
        self.gripper.pack(fill="x", pady=(2, 0))

        connection = _card(telemetry, "Connections", row=0, column=1)
        self.lanes = {}
        for role in LANES:
            headline = _label(connection, bold=True, size=9)
            headline.pack(fill="x")
            detail = _label(connection, fg=MUTED, size=8)
            detail.configure(width=1, height=1)
            detail.pack(fill="x")
            self.lanes[role] = headline, detail

        timing = _card(telemetry, "Latency", row=0, column=2)
        self.latency = _label(timing, mono=True, size=9)
        self.latency.pack(fill="x")
        self.diagnostic_text = tk.StringVar(root)
        _button(timing, "Timing & connection details", self._show_diagnostics).pack(anchor="w", pady=(3, 0))

        footer = tk.Frame(outer, bg=BG)
        footer.grid(row=5, column=0, sticky="ew", padx=4, pady=(4, 0))
        self.phase = _label(footer, bg=BG, fg=ACCENT, bold=True)
        self.phase.pack(side="left", padx=(0, 10))
        self.message = _label(footer, bg=BG)
        self.message.pack(side="left", fill="x", expand=True)
        self.message.bind("<Configure>", lambda event: self.message.configure(wraplength=event.width))
        self.feedback = _label(footer, bg=BG, fg=AMBER)
        self.feedback.pack(side="right")

        self.prompt.trace_add("write", lambda *_: self._refresh_buttons())
        root.bind_all("<F8>", self._stop_key)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self._refresh_buttons()

    def _show_diagnostics(self):
        if self.diagnostics is not None:
            self.diagnostics.lift()
            return
        window = self.diagnostics = tk.Toplevel(self.root, bg=BG, padx=12, pady=10)
        window.title("Timing & connection details")
        window.transient(self.root)
        panel = _label(window, bg=BG, mono=True)
        panel.configure(textvariable=self.diagnostic_text, wraplength=565)
        panel.pack(fill="both", expand=True)
        window.protocol("WM_DELETE_WINDOW", self._close_diagnostics)
        _button(window, "Close", self._close_diagnostics).pack(anchor="e", pady=(8, 0))

    def _close_diagnostics(self):
        self.diagnostics.destroy()
        self.diagnostics = None

    def _stop_key(self, _event):
        self.act("stop")
        return "break"

    def _refresh_buttons(self):
        allowed = _controls(self.view, self.prompt.get())
        for command, enabled in allowed.items():
            state = "normal" if enabled else "disabled"
            if self.buttons[command].cget("state") != state:
                self.buttons[command].configure(state=state)
        choose = "normal" if _can_choose_checkpoint(self.view) and not self._choosing_checkpoint else "disabled"
        if self.checkpoint_button.cget("state") != choose:
            self.checkpoint_button.configure(state=choose)

    def choose_checkpoint(self):
        if self._choosing_checkpoint or not _can_choose_checkpoint(self.view):
            return
        self._dismiss()
        options = {"parent": self.root, "title": "Choose an OpenPI checkpoint directory", "mustexist": True}
        initial_dir = _checkpoint_initial_dir(self.view.checkpoint)
        if initial_dir is None:
            initial_dir = _checkpoint_initial_dir(Path(__file__).resolve().parents[1] / "checkpoints")
        if initial_dir:
            options["initialdir"] = initial_dir
        self._choosing_checkpoint = True
        self._refresh_buttons()
        try:
            directory = filedialog.askdirectory(**options)
        except tk.TclError as error:
            if not self.closed:
                _text(self.feedback, f"Checkpoint picker unavailable ({error})")
            return
        finally:
            self._choosing_checkpoint = False
            if not self.closed:
                self._refresh_buttons()
        if not directory or self.closed:
            return
        if _can_choose_checkpoint(self.view) and self.runtime.request_checkpoint(directory):
            _text(self.feedback, "")
        else:
            _text(self.feedback, "Checkpoint selection unavailable")

    def act(self, command):
        prompt = self.prompt.get().strip()
        if not _controls(self.view, prompt)[command]:
            return
        if command == "stop":
            self._dismiss()
        if self.view is not None and self.view.mode == "live" and command in CONFIRM:
            self._confirm(command, prompt)
        else:
            self._submit(command, prompt)

    def _submit(self, command, prompt, **options):
        _text(self.feedback, "" if self.runtime.request(command, prompt, **options)
              else "Command unavailable. Review the current state.")

    def _dismiss(self):
        if self.dialog is not None:
            self.dialog.destroy()
            self.dialog = None

    def _confirm(self, command, prompt):
        self._dismiss()
        title, detail, action = CONFIRM[command]
        generation = self.view.statuses["gripper"].generation if command == "home-gripper" else None
        if command == "start":
            detail += f"\n\nInstruction: {prompt}"
        dialog = self.dialog = tk.Toplevel(self.root, bg=BG, padx=14, pady=10)
        dialog.title(title)
        dialog.transient(self.root)
        dialog.protocol("WM_DELETE_WINDOW", self._dismiss)
        dialog.bind("<Escape>", lambda _event: self._dismiss())
        label = _label(dialog, detail, bg=BG, fg=TEXT)
        label.configure(wraplength=440)
        label.pack(fill="x", pady=(0, 10))
        buttons = tk.Frame(dialog, bg=BG)
        buttons.pack(fill="x")

        def confirm():
            if self.dialog is not dialog:
                return
            self._dismiss()
            if not _controls(self.view, self.prompt.get())[command] or (
                command == "start" and prompt != self.prompt.get().strip()
            ) or (command == "home-gripper" and self.view.statuses["gripper"].generation != generation):
                _text(self.feedback, "Action changed. Review the current state.")
            elif command == "home-gripper":
                self._submit(command, prompt, expected_generation=generation)
            else:
                self._submit(command, prompt)

        _button(buttons, action, confirm, bg=AMBER, fg=VIEWPORT).pack(side="right")
        cancel = _button(buttons, "Cancel", self._dismiss)
        cancel.pack(side="right", padx=(0, 8))
        cancel.focus_set()

    def close(self):
        if not self.closed:
            self.closed = True
            self.runtime.request("stop")
            if self.timer is not None:
                self.root.after_cancel(self.timer)
            self.root.destroy()

    def tick(self):
        if self.closed:
            return
        started = time.monotonic_ns()
        view = self.view = self.runtime.snapshot()
        now = time.monotonic_ns()
        _text(self.mode, {
            "mock": "SIMULATION  ·  Mock devices",
            "observe": "LIVE OBSERVATION  ·  Motion disabled",
            "live": "LIVE HARDWARE  ·  Motion enabled" if view.motion_allowed else "LIVE HARDWARE  ·  Motion disabled",
        }.get(view.mode, view.mode.upper()), AMBER if view.mode == "live" else BLUE)
        notice = (
            "Stop blocks new commands. Admitted native Home and gripper SDK motion can continue. "
            "Use the hardware stop when immediate physical stopping is needed."
        )
        _text(self.notice, notice if view.mode == "live" else
              ("Device previews only. Motion disabled." if view.mode == "observe" else
               "Simulated sensors and devices. No hardware connected."))
        self._refresh_buttons()
        selection, note = _checkpoint_display(view)
        if self.checkpoint_value.get() != selection:
            self.checkpoint_value.set(selection)
        _text(self.checkpoint_note, note)
        for stream, preview in self.previews.items():
            preview.update(view.frames.get(stream), now)
        arm, gripper = _measurements(view, now)
        _text(self.arm, arm)
        _text(self.gripper, gripper)
        for role, (headline, detail) in self.lanes.items():
            status = view.statuses.get(role)
            caption, reason = _lane_text(role, status, now)
            ready = status is not None and status.state == "ready"
            _text(headline, caption, ACCENT if ready else AMBER)
            _text(detail, reason)
        _text(self.latency, _latency_text(view.stats))
        diagnostic_text = _diagnostic_text(view)
        if self.diagnostic_text.get() != diagnostic_text:
            self.diagnostic_text.set(diagnostic_text)
        _text(self.phase, view.phase.upper(), RED if view.phase == "fault" else ACCENT)
        _text(self.message, view.message)
        elapsed = (time.monotonic_ns() - started) / 1_000_000
        self.timer = self.root.after(max(1, round(self.interval_ms - elapsed)), self.tick)


def run_desktop(runtime, *, prompt, ui_hz=12, ui_cpus=None) -> int:
    """Run the UI on the calling thread. The caller owns runtime shutdown."""
    if not 1 <= ui_hz <= 30:
        raise ValueError("UI refresh must be between 1 and 30 Hz")
    try:
        root = tk.Tk()
    except tk.TclError as error:
        print(f"TacClaw desktop unavailable ({error}). Use --headless for simulation.", file=sys.stderr)
        return 2
    try:
        desktop = _Desktop(root, runtime, prompt, ui_hz)
        runtime.start()
        try:
            pin_current_thread(ui_cpus)
        except (AttributeError, OSError, ValueError) as error:
            _text(desktop.feedback, f"UI CPU affinity unavailable ({error})")
        desktop.tick()
        root.mainloop()
        return 0
    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass
