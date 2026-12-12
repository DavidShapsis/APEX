"""Reusable widgets: cards, pills, key/value rows, the direction slider, toggle
switch, icon buttons, collapsed-panel rails and a scrolling frame. Icons are drawn
on canvases, so no image or emoji fonts are needed.

Colors come from the palette through app.paint(widget, bg="panel", ...), which
repaints everything when the theme changes."""

import sys
import tkinter as tk
from tkinter import ttk

from ax_config import ui_font


def put(widget, **opts):
    """configure() only when something changed, so 1 Hz refreshes do not flicker."""
    cache = widget.__dict__.setdefault("_put", {})
    changed = {k: v for k, v in opts.items() if cache.get(k) != v}
    if changed:
        widget.configure(**changed)
        cache.update(changed)


def label(app, parent, text="", fg="fg", bg="panel", font="norm", **kw):
    w = tk.Label(parent, text=text, font=app.fonts[font], bd=0, **kw)
    return app.paint(w, bg=bg, fg=fg)


def frame(app, parent, bg="panel", **kw):
    return app.paint(tk.Frame(parent, bd=0, highlightthickness=0, **kw), bg=bg)


def wrapping(lbl, margin=8):
    """Keep a label wrapped to the width of its parent."""
    lbl.configure(justify="left", anchor="w")
    lbl.master.bind("<Configure>", lambda e: lbl.configure(wraplength=max(80, e.width - margin)), add="+")
    return lbl


class Card(tk.Frame):
    """Bordered box with a title, optional info text and status chip (ApexCard)."""

    def __init__(self, app, parent, title, info=None, chip=False):
        super().__init__(parent, bd=0, highlightthickness=1)
        app.paint(self, bg="panel", highlightbackground="line", highlightcolor="line")
        app.paint(tk.Frame(self, height=2, bd=0), bg="accent").pack(fill="x", padx=14)
        head = frame(app, self)
        head.pack(fill="x", padx=12, pady=(7, 4))
        label(app, head, title.upper(), font="label").pack(side="left")
        self.info_lbl = None
        if info:
            self.info_btn = IconButton(app, head, "info", self._toggle_info, size=20)
            self.info_btn.pack(side="left", padx=(6, 0))
        self.chip = None
        if chip:
            self.chip = Pill(app, head, "--")
            self.chip.pack(side="right")
        self.body = frame(app, self)
        self.body.pack(fill="both", expand=True, padx=12, pady=(0, 10))
        if info:
            self.info_lbl = label(app, self, info, fg="muted", bg="well", font="small", padx=10, pady=8)
            wrapping(self.info_lbl, 50)

    def _toggle_info(self):
        if self.info_lbl.winfo_manager():
            self.info_lbl.pack_forget()
        else:
            self.info_lbl.pack(fill="x", padx=12, pady=(0, 8), before=self.body)


class Pill(tk.Label):
    """Small status tag. live = filled red; tint = palette key for text and border."""

    def __init__(self, app, master, text, bg_role="panel"):
        super().__init__(master, text=text, font=app.fonts["pill"], bd=0, highlightthickness=1, padx=7, pady=1)
        self.app, self.live, self.tint = app, False, None
        app.themed.append(self)
        self.redraw()

    def set(self, text, live=False, tint=None):
        put(self, text=text)
        if (live, tint) != (self.live, self.tint):
            self.live, self.tint = live, tint
            self.redraw()

    def redraw(self):
        p = self.app.pal
        border = p["accent_hi"] if self.live else p[self.tint or "line"]
        self.configure(bg=p["accent"] if self.live else p["well"],
                       fg="#ffffff" if self.live else p[self.tint or "muted"],
                       highlightbackground=border, highlightcolor=border)


class Rows(tk.Frame):
    """A well of "name ... value" rows. set() updates one value and its color.

    Drawn as one read-only Text, so the rows can be highlighted with the mouse
    and copied (Ctrl+C, or right-click). Values are right-aligned with a tab
    stop that follows the width. While part of it is selected, updates wait,
    so the 1 s refresh does not wipe the selection."""

    PADX = 8

    def __init__(self, app, parent, names, title=None):
        super().__init__(parent, bd=0, highlightthickness=0)
        app.paint(self, bg="panel")
        if title:
            label(app, self, title.upper(), fg="muted", font="label").pack(anchor="w", pady=(6, 2))
        self.app, self.names = app, list(names)
        self.texts = {name: "--" for name in self.names}
        self.colors = {name: "muted" for name in self.names}
        self._dirty = False
        t = self.text = tk.Text(self, height=len(self.names), wrap="none", font=app.fonts["mono"], bd=0,
                                highlightthickness=1, padx=self.PADX, pady=2, spacing1=1, spacing3=1,
                                cursor="xterm", takefocus=0, exportselection=True)
        app.paint(t, bg="well", fg="fg", highlightbackground="line", highlightcolor="line",
                  selectbackground="accent")
        t.configure(selectforeground="#ffffff", inactiveselectbackground=app.pal["accent"])
        t.pack(fill="x")
        for i, name in enumerate(self.names):
            t.insert("end", ("\n" if i else "") + name, "name", "\t--", "c_muted")
        t.configure(state="disabled")
        t.bind("<Configure>", self._tabs, add="+")
        t.bind("<<Selection>>", self._flush, add="+")
        # The page scrolls on the wheel (ScrollFrame); this box itself never should.
        for seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            t.bind(seq, lambda e: t.after_idle(lambda: t.yview_moveto(0)), add="+")
        make_copyable(app, t)
        app.themed.append(self)
        self.redraw()

    def _tabs(self, event):
        t = self.text
        t.configure(tabs=(max(40, event.width - 2 * self.PADX - 4), "right"))

    def redraw(self):
        t, p = self.text, self.app.pal
        t.tag_configure("name", foreground=p["muted"])
        for role in set(self.colors.values()) | {"muted", "fg"}:
            t.tag_configure("c_" + role, foreground=p[role])
        t.configure(inactiveselectbackground=p["accent"])

    def set(self, name, text, color="fg"):
        color = "muted" if text == "--" else color
        if self.texts[name] == text and self.colors[name] == color:
            return
        self.texts[name], self.colors[name] = text, color
        if self.text.tag_ranges("sel"):
            self._dirty = True              # write it once the selection is gone
            return
        self._write(name)

    def _write(self, name):
        t, color = self.text, self.colors[name]
        line = self.names.index(name) + 1
        t.tag_configure("c_" + color, foreground=self.app.pal[color])
        t.configure(state="normal")
        t.delete("{}.0".format(line), "{}.end".format(line))
        t.insert("{}.0".format(line), name, "name", "\t" + self.texts[name], "c_" + color)
        t.configure(state="disabled")

    def _flush(self, _event=None):
        if self._dirty and not self.text.tag_ranges("sel"):
            self._dirty = False
            for name in self.names:
                self._write(name)

    def as_text(self):
        return "\n".join("{}: {}".format(name, self.texts[name]) for name in self.names)


# ---------------------------------------------------------------- copying text

def copy_text(widget, text):
    """Put text on the Windows clipboard."""
    if text:
        widget.clipboard_clear()
        widget.clipboard_append(text)


def _popup(app, event, items):
    """A small right-click menu. items: [(label, callback or None)]."""
    p = app.pal
    menu = tk.Menu(app, tearoff=0, bg=p["panel2"], fg=p["fg"], activebackground=p["accent"],
                   activeforeground="#ffffff", disabledforeground=p["muted"], bd=0)
    for text, command in items:
        menu.add_command(label=text, command=command or (lambda: None),
                         state="normal" if command else "disabled")
    try:
        menu.tk_popup(event.x_root, event.y_root)
    finally:
        menu.grab_release()


def make_copyable(app, t):
    """Read-only Text: click to focus (so Ctrl+C works), right-click to copy."""
    t.bind("<Button-1>", lambda e: t.focus_set(), add="+")

    def selected():
        r = t.tag_ranges("sel")
        return t.get(r[0], r[1]) if r else ""

    def copy_sel(_e=None):
        copy_text(t, selected().replace("\t", ": "))
        return "break"

    t.bind("<Control-c>", copy_sel)
    t.bind("<Control-C>", copy_sel)

    def menu(event):
        line = t.get("@{},{} linestart".format(event.x, event.y), "@{},{} lineend".format(event.x, event.y))
        _popup(app, event, [
            ("Copy", (lambda: copy_text(t, selected().replace("\t", ": "))) if selected() else None),
            ("Copy line", (lambda: copy_text(t, line.replace("\t", ": "))) if line.strip() else None),
            ("Copy all", lambda: copy_text(t, t.get("1.0", "end-1c").replace("\t", ": "))),
            ("Select all", lambda: (t.focus_set(), t.tag_add("sel", "1.0", "end-1c"))),
        ])
    t.bind("<Button-3>", menu, add="+")


def install_copy_support(app):
    """App wide: right-click any text label to copy it. Read-only Text boxes
    (the log, the JSON tab, the value tables) get make_copyable() themselves."""
    def label_menu(event):
        try:
            text = str(event.widget.cget("text"))
        except tk.TclError:
            return
        if text.strip():
            _popup(app, event, [("Copy", lambda: copy_text(app, text))])
    app.bind_class("Label", "<Button-3>", label_menu, add="+")


class ScrollFrame(tk.Frame):
    """Vertically scrolling area. Put children in .inner."""

    def __init__(self, app, parent, bg="bg"):
        super().__init__(parent, bd=0, highlightthickness=0)
        app.paint(self, bg=bg)
        self.canvas = app.paint(tk.Canvas(self, highlightthickness=0, bd=0, height=10, width=10), bg=bg)
        bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        self.canvas.pack(side="left", fill="both", expand=True)
        self.inner = frame(app, self.canvas, bg=bg)
        win = self.canvas.create_window(0, 0, window=self.inner, anchor="nw")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=(0, 0, e.width, e.height)))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(win, width=e.width))
        for seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            app.bind_all(seq, self._wheel, add="+")

    def _wheel(self, event):
        try:
            w = self.winfo_containing(event.x_root, event.y_root)
        except (KeyError, tk.TclError):
            return
        if w is None or not str(w).startswith(str(self)) or self.inner.winfo_height() <= self.canvas.winfo_height():
            return
        up = event.num == 4 or getattr(event, "delta", 0) > 0
        step = 3 if sys.platform != "darwin" else 1
        self.canvas.yview_scroll(-step if up else step, "units")


class DirectionSlider(tk.Canvas):
    """-90 to +90: solid red track with a white thumb, as in the iOS app. Drag, click
    or use the arrow keys."""

    def __init__(self, app, master, on_change, bg_role="panel"):
        super().__init__(master, height=int(34 * app.ui_scale), width=160, highlightthickness=0, bd=0,
                         cursor="hand2", takefocus=1)
        self.app, self.on_change, self.bg_role = app, on_change, bg_role
        self.angle, self.enabled = 0, True
        app.themed.append(self)
        self.bind("<Configure>", lambda e: self.redraw())
        self.bind("<Button-1>", self._drag)
        self.bind("<B1-Motion>", self._drag)
        self.bind("<Left>", lambda e: self._commit(self.angle - 5))
        self.bind("<Right>", lambda e: self._commit(self.angle + 5))

    def set(self, angle, enabled):
        if (angle, enabled) != (self.angle, self.enabled):
            self.angle, self.enabled = angle, enabled
            self.redraw()

    def _geometry(self):
        h = self.winfo_height()
        r = h * 0.38
        return h, r, max(1.0, self.winfo_width() - 2 * r - 2)

    def _drag(self, event):
        if not self.enabled:
            return
        self.focus_set()
        _, r, usable = self._geometry()
        t = min(max((event.x - r - 1) / usable, 0.0), 1.0)
        self._commit(int(round(t * 180 - 90)))

    def _commit(self, value):
        value = max(-90, min(90, value))
        if self.enabled and value != self.angle:
            self.angle = value
            self.redraw()
            self.on_change(value)

    def redraw(self):
        p = self.app.pal
        self.delete("all")
        self.configure(bg=p[self.bg_role])
        h, r, usable = self._geometry()
        y = h / 2
        track = p["accent"] if self.enabled else p["btn_line"]
        self.create_line(r + 1, y, r + 1 + usable, y, fill=track, width=h * 0.26, capstyle="round")
        x = r + 1 + usable * (self.angle + 90) / 180.0
        self.create_oval(x - r, y - r, x + r, y + r, fill="#ffffff" if self.enabled else p["muted"],
                         outline=p["line"])


class ToggleSwitch(tk.Canvas):
    """On/off switch bound to a BooleanVar."""

    W, H = 40, 22

    def __init__(self, app, master, variable, bg_role="panel"):
        super().__init__(master, width=self.W, height=self.H, highlightthickness=0, bd=0, cursor="hand2")
        self.app, self.var, self.bg_role = app, variable, bg_role
        app.themed.append(self)
        self.bind("<Button-1>", lambda e: self.var.set(not self.var.get()))
        self._trace = variable.trace_add("write", lambda *a: self.redraw())
        self.bind("<Destroy>", self._on_destroy)
        self.redraw()

    def _on_destroy(self, _e):
        try:
            self.var.trace_remove("write", self._trace)
        except (tk.TclError, ValueError):
            pass

    def redraw(self):
        if not self.winfo_exists():
            return
        p = self.app.pal
        self.delete("all")
        self.configure(bg=p[self.bg_role])
        on = bool(self.var.get())
        h, w, r = self.H, self.W, self.H / 2 - 1
        track = p["accent"] if on else p["btn_line"]
        self.create_line(h / 2, h / 2, w - h / 2, h / 2, fill=track, width=h - 2, capstyle="round")
        kx = w - r - 1 if on else r + 1
        self.create_oval(kx - r + 3, 4, kx + r - 3, h - 4, fill="#ffffff", outline="")


class IconButton(tk.Canvas):
    """Small drawn icon button."""

    def __init__(self, app, master, kind, command=None, size=22, bg_role="panel"):
        super().__init__(master, width=size, height=size, highlightthickness=0, bd=0, cursor="hand2")
        self.app, self.kind, self.command, self.size, self.bg_role = app, kind, command, size, bg_role
        self._hover = False
        app.themed.append(self)
        self.bind("<Button-1>", lambda e: self.command and self.command())
        self.bind("<Enter>", lambda e: self._set_hover(True))
        self.bind("<Leave>", lambda e: self._set_hover(False))
        self.redraw()

    def _set_hover(self, hover):
        self._hover = hover
        self.redraw()

    def set_kind(self, kind):
        self.kind = kind
        self.redraw()

    def redraw(self):
        if not self.winfo_exists():
            return
        p, s = self.app.pal, self.size
        self.delete("all")
        self.configure(bg=p[self.bg_role])
        if self._hover:
            self.create_oval(1, 1, s - 1, s - 1, fill=p["btn_line"], outline="")
        c = p["fg"] if self._hover else p["muted"]
        m, k = s / 2, s * 0.22
        triangles = {
            "left": (m + k * 0.6, m - k, m - k * 0.7, m, m + k * 0.6, m + k),
            "right": (m - k * 0.6, m - k, m + k * 0.7, m, m - k * 0.6, m + k),
            "down": (m - k, m - k * 0.6, m + k, m - k * 0.6, m, m + k * 0.7),
            "up": (m - k, m + k * 0.6, m + k, m + k * 0.6, m, m - k * 0.7),
        }
        if self.kind in triangles:
            self.create_polygon(*triangles[self.kind], fill=c, outline=c)
        elif self.kind == "info":
            red = p["accent_hi"]
            self.create_oval(3, 3, s - 3, s - 3, outline=red, width=1.5)
            self.create_text(m, m + 0.5, text="i", fill=red, font=(ui_font(), 8, "bold"))
        elif self.kind == "menu":
            for dy in (-0.22, 0, 0.22):
                y = m + s * dy
                self.create_line(s * 0.24, y, s * 0.76, y, fill=c, width=max(2, s * 0.09), capstyle="round")
        elif self.kind in ("fullscreen", "exit_fullscreen"):
            a, b, arm = s * 0.22, s * 0.78, s * 0.2
            width = max(2, s * 0.08)
            for cx, cy, dx, dy in ((a, a, 1, 1), (b, a, -1, 1), (a, b, 1, -1), (b, b, -1, -1)):
                if self.kind == "fullscreen":
                    pts = (cx, cy + dy * arm, cx, cy, cx + dx * arm, cy)
                else:
                    px, py = m - dx * s * 0.11, m - dy * s * 0.11
                    pts = (px - dx * s * 0.16, py, px, py, px, py - dy * s * 0.16)
                self.create_line(*pts, fill=c, width=width, capstyle="round", joinstyle="round")


class Rail(tk.Canvas):
    """Thin strip shown in place of a collapsed panel. Click it to open the panel."""

    def __init__(self, app, master, side, text, command):
        super().__init__(master, width=26, highlightthickness=0, bd=0, cursor="hand2")
        self.app, self.side, self.text = app, side, text
        app.themed.append(self)
        self.bind("<Button-1>", lambda e: command())
        self.bind("<Configure>", lambda e: self.redraw())
        self.bind("<Enter>", lambda e: self.redraw(True))
        self.bind("<Leave>", lambda e: self.redraw(False))

    def redraw(self, hover=False):
        p = self.app.pal
        self.delete("all")
        self.configure(bg=p["panel2"] if hover else p["panel"])
        c = p["fg"] if hover else p["muted"]
        m = 13
        tip = 4 if self.side == "left" else -4
        self.create_polygon(m - tip * 0.75, 14, m + tip, 20, m - tip * 0.75, 26, fill=c, outline=c)
        self.create_text(m, 40, text=self.text, angle=90 if self.side == "left" else 270,
                         anchor="e" if self.side == "left" else "w", fill=c, font=(ui_font(), 9, "bold"))
