"""APEX Mission Control launcher. This file is what becomes APEXMissionControl.exe.
It is the Rocket Ground Station launcher, adapted for this app.

It runs the app code from one of two places:

  app_code\\       next to the .exe: code downloaded with "Update from repo"
  built-in        the code that was packed into the .exe when it was built

If the downloaded code fails to start, the launcher falls back to the built-in
code and says why, so a bad update can never lock you out.

The updater downloads a GitHub repo (or any .zip link), finds the folder that
holds apex_station.py, checks every .py file compiles and that every module
it imports is inside this .exe, then installs it. The old code is kept in
app_code_previous\\ so it can be restored.

Start options:
  APEXMissionControl.exe --update    open only the updater window
  APEXMissionControl.exe --builtin   ignore downloaded code this time

Can also be run from source: python apex_launcher.py
"""

import ast
import datetime
import importlib
import importlib.util
import io
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import traceback
import urllib.error
import urllib.parse
import urllib.request
import zipfile

LAUNCHER_VERSION = "1.0"
DEFAULT_REPO = "https://github.com/DavidShapsis/APEX/tree/main/Windows App"
APP_MODULES = ("apex_station",)     # plus every ax_* module
ENTRY_FILE = "apex_station.py"
USER_AGENT = "APEXMissionControl-updater/" + LAUNCHER_VERSION

FROZEN = getattr(sys, "frozen", False)
APP_DIR = os.path.dirname(sys.executable) if FROZEN else os.path.dirname(os.path.abspath(__file__))
BUILTIN_DIR = os.path.join(getattr(sys, "_MEIPASS", APP_DIR), "builtin_code") if FROZEN else APP_DIR
CODE_DIR = os.path.join(APP_DIR, "app_code")
PREV_DIR = os.path.join(APP_DIR, "app_code_previous")
NEW_DIR = os.path.join(APP_DIR, "app_code_new")
SETTINGS_PATH = os.path.join(APP_DIR, "updater_settings.json")
LOG_PATH = os.path.join(APP_DIR, "updater_log.txt")

CURRENT = {"label": None, "dir": None, "info": None}
RESTART_REQUESTED = False
STARTUP_ERRORS = []


def _bundle_hints():
    """Never called. PyInstaller scans these imports and packs the modules, so
    app code fetched later can use them without rebuilding the .exe."""
    import argparse, array, asyncio, base64, binascii, bisect, calendar, collections, colorsys  # noqa
    import concurrent.futures, configparser, contextlib, copy, csv, ctypes, dataclasses  # noqa
    import datetime, decimal, difflib, enum, fnmatch, fractions, functools, glob, gzip  # noqa
    import hashlib, heapq, hmac, html, http.client, http.server, io, ipaddress, itertools  # noqa
    import json, logging, logging.handlers, math, mimetypes, operator, os, pathlib, pickle  # noqa
    import platform, pprint, queue, random, re, secrets, select, selectors, shlex, shutil  # noqa
    import signal, socket, socketserver, sqlite3, ssl, statistics, string, struct  # noqa
    import subprocess, tempfile, textwrap, threading, time, timeit, traceback, typing  # noqa
    import unicodedata, urllib.parse, urllib.request, uuid, webbrowser, xml.etree.ElementTree  # noqa
    import zipfile, zlib  # noqa
    import tkinter, tkinter.colorchooser, tkinter.filedialog, tkinter.font, tkinter.messagebox  # noqa
    import tkinter.scrolledtext, tkinter.simpledialog, tkinter.ttk  # noqa
    import PIL.Image, PIL.ImageDraw, PIL.ImageFont, PIL.ImageOps, PIL.ImageTk, PIL._tkinter_finder  # noqa
    import imageio_ffmpeg  # noqa
    if sys.platform == "win32":
        import winsound, msvcrt  # noqa


# ---------------------------------------------------------------------------
# small helpers
# ---------------------------------------------------------------------------

def log(msg):
    line = "{} {}".format(datetime.datetime.now().isoformat(timespec="seconds"), msg)
    try:
        with open(LOG_PATH, "a", encoding="utf-8") as f:
            f.write(line + "\n")
    except OSError:
        pass


def load_settings():
    try:
        with open(SETTINGS_PATH, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def save_settings(s):
    try:
        with open(SETTINGS_PATH, "w", encoding="utf-8") as f:
            json.dump(s, f, indent=2)
    except OSError:
        pass


def read_info(folder):
    try:
        with open(os.path.join(folder, "source.json"), "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return None


def describe_info(info):
    if not info:
        return "unknown"
    if info.get("kind") == "github":
        s = "{}/{} @ {}".format(info.get("owner"), info.get("repo"), (info.get("sha") or "")[:7])
        if info.get("ref"):
            s += " ({})".format(info["ref"])
    else:
        s = info.get("url", "zip")
    if info.get("date"):
        s += ", committed " + info["date"][:10]
    return s


def describe_current():
    if CURRENT["label"] == "downloaded":
        return "Code: downloaded, " + describe_info(CURRENT["info"])
    if CURRENT["label"] == "built-in":
        return "Code: built-in (launcher {})".format(LAUNCHER_VERSION)
    return "Code: not started"


# ---------------------------------------------------------------------------
# source links
# ---------------------------------------------------------------------------

def parse_source(link, ref_override=""):
    """Accepts:
       https://github.com/OWNER/REPO
       https://github.com/OWNER/REPO/tree/BRANCH/sub/folder
       https://github.com/OWNER/REPO.git,  git@github.com:OWNER/REPO.git,  OWNER/REPO
       any https link ending in .zip
    """
    u = (link or "").strip()
    if not u:
        raise ValueError("Enter a repo link")
    m = re.match(r"^git@github\.com:([^/]+)/(.+?)(\.git)?$", u)
    if m:
        u = "https://github.com/{}/{}".format(m.group(1), m.group(2))
    if re.match(r"^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$", u):
        u = "https://github.com/" + u
    if "://" not in u:
        u = "https://" + u
    p = urllib.parse.urlparse(u)
    host = p.netloc.lower()
    if host in ("github.com", "www.github.com"):
        parts = [urllib.parse.unquote(x) for x in p.path.strip("/").split("/") if x]
        if len(parts) < 2:
            raise ValueError("A GitHub link needs an owner and a repo: https://github.com/OWNER/REPO")
        owner, repo = parts[0], parts[1]
        if repo.endswith(".git"):
            repo = repo[:-4]
        ref, sub = None, ""
        if len(parts) >= 4 and parts[2] in ("tree", "blob"):
            ref = parts[3]
            rest = parts[4:]
            if parts[2] == "blob" and rest:
                rest = rest[:-1]          # link to a file: use its folder
            sub = "/".join(rest)
        if ref_override.strip():
            ref = ref_override.strip()
        return {"kind": "github", "owner": owner, "repo": repo, "ref": ref, "subdir": sub}
    if p.scheme in ("http", "https") and p.path.lower().endswith(".zip"):
        return {"kind": "zip", "url": u, "subdir": ""}
    raise ValueError("Use a GitHub repo link (https://github.com/OWNER/REPO) or a link to a .zip file")


def http_get(url, token=None, accept=None, timeout=30):
    headers = {"User-Agent": USER_AGENT}
    if accept:
        headers["Accept"] = accept
    if token:
        headers["Authorization"] = "Bearer " + token
    if "api.github.com" in url:
        headers["X-GitHub-Api-Version"] = "2022-11-28"
    req = urllib.request.Request(url, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.read()
    except urllib.error.HTTPError as e:
        if e.code == 404:
            raise RuntimeError("Not found (404). Check the link and branch. A private repo needs a token.")
        if e.code in (401, 403):
            left = e.headers.get("X-RateLimit-Remaining")
            if left == "0":
                raise RuntimeError("GitHub rate limit reached (60 requests per hour without a token). "
                                   "Wait, or add a token.")
            raise RuntimeError("Access denied ({}). For a private repo, add a token with read access.".format(e.code))
        raise RuntimeError("Server answered HTTP {}".format(e.code))
    except urllib.error.URLError as e:
        raise RuntimeError("Cannot reach {} ({}). Check the internet connection.".format(
            urllib.parse.urlparse(url).netloc, e.reason))


GITHUB_API = "https://api.github.com"


def check_latest(src, token=None):
    """Returns info about what would be installed (no download of the code)."""
    if src["kind"] != "github":
        return {"kind": "zip", "url": src["url"], "subdir": ""}
    base = "{}/repos/{}/{}".format(GITHUB_API, urllib.parse.quote(src["owner"]), urllib.parse.quote(src["repo"]))
    ref = src.get("ref")
    if not ref:
        meta = json.loads(http_get(base, token, "application/vnd.github+json"))
        ref = meta.get("default_branch") or "main"
    c = json.loads(http_get(base + "/commits/" + urllib.parse.quote(ref, safe=""), token,
                            "application/vnd.github+json"))
    commit = c.get("commit", {})
    return {"kind": "github", "owner": src["owner"], "repo": src["repo"], "ref": ref,
            "subdir": src.get("subdir", ""), "sha": c.get("sha", ""),
            "message": (commit.get("message") or "").splitlines()[0][:120],
            "date": (commit.get("committer") or {}).get("date") or (commit.get("author") or {}).get("date") or ""}


def download_zip(info, token=None):
    if info["kind"] == "github":
        url = "{}/repos/{}/{}/zipball/{}".format(GITHUB_API, urllib.parse.quote(info["owner"]),
                                                 urllib.parse.quote(info["repo"]), info["sha"])
        return http_get(url, token, timeout=120)
    return http_get(info["url"], token=None, timeout=120)


# ---------------------------------------------------------------------------
# install
# ---------------------------------------------------------------------------

def _local_imports(src_text):
    """Top-level module names a file imports, leaving out optional imports
    written inside a try block (those are allowed to fail)."""
    names = set()
    tree = ast.parse(src_text)
    optional = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Try):
            for stmt in node.body:
                for sub in ast.walk(stmt):
                    optional.add(id(sub))
    for node in ast.walk(tree):
        if id(node) in optional:
            continue
        if isinstance(node, ast.Import):
            for a in node.names:
                names.add(a.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            names.add(node.module.split(".")[0])
    return names


def module_available(name):
    if name in sys.builtin_module_names:
        return True
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError):
        return False


def stage_zip(data, subdir, info):
    """Unpack the code from a zip into app_code_new. Returns (file list, warnings)."""
    try:
        zf = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        raise RuntimeError("The download is not a valid zip file")
    names = [n for n in zf.namelist() if not n.endswith("/")]
    hits = []
    for n in names:
        if n == ENTRY_FILE or n.endswith("/" + ENTRY_FILE):
            folder = n[:-len(ENTRY_FILE)]
            # GitHub zips put everything in one top folder (owner-repo-sha/)
            inner = folder.split("/", 1)[1] if (info.get("kind") == "github" and "/" in folder) else folder
            if subdir and inner.rstrip("/") != subdir.strip("/"):
                continue
            hits.append(folder)
    if not hits:
        where = " in folder '{}'".format(subdir) if subdir else ""
        raise RuntimeError("No {} found{} in that repo".format(ENTRY_FILE, where))
    root = min(hits, key=lambda f: (f.count("/"), len(f)))

    if os.path.isdir(NEW_DIR):
        shutil.rmtree(NEW_DIR)
    os.makedirs(NEW_DIR)
    copied = []
    for n in names:
        if not n.startswith(root):
            continue
        rel = n[len(root):]
        app_py = rel == ENTRY_FILE or (rel.startswith("ax_") and rel.endswith(".py"))   # not build_exe.py etc.
        ok = (("/" not in rel and (app_py or rel in ("requirements.txt", "README.md")))
              or (rel.startswith("assets/") and rel.count("/") == 1
                  and rel.lower().endswith((".png", ".ico", ".gif"))))
        if not ok:
            continue
        dest = os.path.normpath(os.path.join(NEW_DIR, rel))
        if not dest.startswith(os.path.normpath(NEW_DIR) + os.sep):
            continue                      # never write outside the staging folder
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        with open(dest, "wb") as f:
            f.write(zf.read(n))
        copied.append(rel)

    # every .py must compile, and its imports must exist in this .exe
    local = {os.path.splitext(r)[0] for r in copied if r.endswith(".py")}
    missing = set()
    for rel in copied:
        if not rel.endswith(".py"):
            continue
        with open(os.path.join(NEW_DIR, rel), "rb") as f:
            text = f.read()
        try:
            compile(text, rel, "exec")
        except SyntaxError as e:
            shutil.rmtree(NEW_DIR, ignore_errors=True)
            raise RuntimeError("{} has a syntax error on line {}: {}".format(rel, e.lineno, e.msg))
        for name in _local_imports(text.decode("utf-8", "replace")):
            if name not in local and name != "apex_launcher" and not module_available(name):
                missing.add(name)
    warnings = []
    if missing:
        warnings.append("These modules are imported but are not inside this .exe: {}. That code "
                        "will fail to start (the launcher then falls back to the built-in code). "
                        "Rebuild the .exe to include them.".format(", ".join(sorted(missing))))
    info = dict(info)
    info["installed"] = datetime.datetime.now().isoformat(timespec="seconds")
    info["root_in_zip"] = root
    with open(os.path.join(NEW_DIR, "source.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, indent=2)
    return copied, warnings


def activate_staged():
    """app_code -> app_code_previous, app_code_new -> app_code."""
    if os.path.isdir(PREV_DIR):
        shutil.rmtree(PREV_DIR)
    if os.path.isdir(CODE_DIR):
        os.rename(CODE_DIR, PREV_DIR)
    os.rename(NEW_DIR, CODE_DIR)
    log("installed " + describe_info(read_info(CODE_DIR)))


def restore_previous():
    if not os.path.isdir(PREV_DIR):
        raise RuntimeError("There is no previous version to restore")
    tmp = CODE_DIR + "_swap"
    if os.path.isdir(tmp):
        shutil.rmtree(tmp)
    if os.path.isdir(CODE_DIR):
        os.rename(CODE_DIR, tmp)
    os.rename(PREV_DIR, CODE_DIR)
    if os.path.isdir(tmp):
        os.rename(tmp, PREV_DIR)
    log("restored previous: " + describe_info(read_info(CODE_DIR)))


def use_builtin():
    if not os.path.isdir(CODE_DIR):
        raise RuntimeError("Already using the built-in code")
    if os.path.isdir(PREV_DIR):
        shutil.rmtree(PREV_DIR)
    os.rename(CODE_DIR, PREV_DIR)
    log("switched to built-in code")


# ---------------------------------------------------------------------------
# update window
# ---------------------------------------------------------------------------

def open_update_window(parent=None, on_restart=None):
    """Opens the updater. parent: the app's Tk root (or None for a standalone window).
    on_restart: called to close the app and start again with the new code."""
    import tkinter as tk
    from tkinter import messagebox, ttk

    standalone = parent is None
    win = tk.Tk() if standalone else tk.Toplevel(parent)
    if standalone:
        for folder in (CODE_DIR, BUILTIN_DIR):
            icon = os.path.join(folder, "assets", "logo_48.png")
            if os.path.isfile(icon):
                try:
                    win.iconphoto(True, tk.PhotoImage(master=win, file=icon))
                    break
                except tk.TclError:
                    pass
    win.title("Update from repo")
    win.geometry("780x480")
    win.minsize(700, 420)
    pal = getattr(parent, "pal", None)       # match the app's dark / light colors
    if pal:
        win.configure(bg=pal["panel"])
        ttk.Style(win).configure("Muted.TLabel", foreground=pal["muted"])
    if not standalone:
        win.transient(parent)
    st = load_settings()
    frm = ttk.Frame(win, padding=12)
    frm.pack(fill="both", expand=True)
    frm.columnconfigure(1, weight=1)

    ttk.Label(frm, text="Repo link").grid(row=0, column=0, sticky="w", pady=3)
    link_var = tk.StringVar(value=st.get("repo_link") or DEFAULT_REPO)
    link_ent = ttk.Entry(frm, textvariable=link_var)
    link_ent.grid(row=0, column=1, columnspan=3, sticky="ew", pady=3)
    ttk.Label(frm, text="Branch (optional)").grid(row=1, column=0, sticky="w", pady=3)
    ref_var = tk.StringVar(value=st.get("branch", ""))
    ttk.Entry(frm, textvariable=ref_var, width=18).grid(row=1, column=1, sticky="w", pady=3)
    ttk.Label(frm, text="Token (private repos)").grid(row=2, column=0, sticky="w", pady=3)
    tok_var = tk.StringVar(value=st.get("token", ""))
    ttk.Entry(frm, textvariable=tok_var, show="*", width=30).grid(row=2, column=1, sticky="w", pady=3)
    remember_var = tk.BooleanVar(value=bool(st.get("token")))
    ttk.Checkbutton(frm, text="Remember token (saved as plain text)", variable=remember_var).grid(
        row=2, column=2, columnspan=2, sticky="w")
    ttk.Label(frm, text="Examples:  https://github.com/OWNER/REPO\n"
                        "                 https://github.com/OWNER/REPO/tree/main/Windows App",
              style="Muted.TLabel" if pal else "TLabel").grid(row=3, column=0, columnspan=4, sticky="w", pady=(0, 6))

    cur_lbl = ttk.Label(frm, text="Running now: " + describe_current().replace("Code: ", ""))
    cur_lbl.grid(row=4, column=0, columnspan=4, sticky="w")
    inst = read_info(CODE_DIR)
    inst_txt = "Installed download: " + (describe_info(inst) if inst else "none (using built-in code)")
    inst_lbl = ttk.Label(frm, text=inst_txt)
    inst_lbl.grid(row=5, column=0, columnspan=4, sticky="w", pady=(0, 6))

    out = tk.Text(frm, height=10, wrap="word", relief="solid", borderwidth=1)
    out.grid(row=6, column=0, columnspan=4, sticky="nsew")
    if pal:
        out.configure(bg=pal["well"], fg=pal["fg"], insertbackground=pal["fg"])
    frm.rowconfigure(6, weight=1)

    btns = ttk.Frame(frm)
    btns.grid(row=7, column=0, columnspan=4, sticky="ew", pady=(8, 0))
    state = {"busy": False, "checked": None}

    def say(text):
        out.insert("end", text + "\n")
        out.see("end")

    def remember():
        s = load_settings()
        s["repo_link"] = link_var.get().strip()
        s["branch"] = ref_var.get().strip()
        if remember_var.get() and tok_var.get().strip():
            s["token"] = tok_var.get().strip()
        else:
            s.pop("token", None)
        save_settings(s)

    def run_bg(work, done):
        if state["busy"]:
            return
        state["busy"] = True
        for b in btns.winfo_children():
            b.configure(state="disabled")
        result = {}

        def target():
            try:
                result["value"] = work()
            except Exception as e:  # shown to the user, never crashes the app
                result["error"] = str(e) or e.__class__.__name__
                log("update error: " + traceback.format_exc())

        t = threading.Thread(target=target, daemon=True)
        t.start()

        def poll():
            if t.is_alive():
                win.after(100, poll)
                return
            state["busy"] = False
            for b in btns.winfo_children():
                b.configure(state="normal")
            if "error" in result:
                say("ERROR: " + result["error"])
            else:
                done(result.get("value"))
        poll()

    def do_check():
        try:
            src = parse_source(link_var.get(), ref_var.get())
        except ValueError as e:
            say("ERROR: {}".format(e))
            return
        remember()
        say("Checking {} ...".format(link_var.get().strip()))

        def done(info):
            state["checked"] = info
            say("Latest: " + describe_info(info))
            if info.get("message"):
                say('  "{}"'.format(info["message"]))
            if inst and info.get("sha") and inst.get("sha") == info.get("sha"):
                say("  This is the version already installed.")
        run_bg(lambda: check_latest(src, tok_var.get().strip() or None), done)

    def do_fetch():
        try:
            src = parse_source(link_var.get(), ref_var.get())
        except ValueError as e:
            say("ERROR: {}".format(e))
            return
        remember()
        token = tok_var.get().strip() or None
        say("Fetching {} ...".format(link_var.get().strip()))

        def work():
            info = check_latest(src, token)
            data = download_zip(info, token)
            files, warnings = stage_zip(data, src.get("subdir", ""), info)
            return info, files, warnings, len(data)

        def done(res):
            info, files, warnings, size = res
            say("Downloaded {} KB: {}".format(size // 1024, describe_info(info)))
            say("Files: " + ", ".join(sorted(files)))
            for w in warnings:
                say("WARNING: " + w)
            msg = "Install this version?\n\n{}\n{}".format(describe_info(info), info.get("message", ""))
            if warnings:
                msg += "\n\nWARNING:\n" + "\n".join(warnings)
            if not messagebox.askyesno("Install update", msg, parent=win):
                shutil.rmtree(NEW_DIR, ignore_errors=True)
                say("Not installed.")
                return
            try:
                activate_staged()
            except OSError as e:
                say("ERROR: could not install: {}".format(e))
                return
            say("Installed. It runs after a restart.")
            inst_lbl.configure(text="Installed download: " + describe_info(read_info(CODE_DIR)))
            ask_restart()
        run_bg(work, done)

    def ask_restart():
        if messagebox.askyesno("Restart", "Restart the app now to use it?\n"
                               "(If the robot is walking in manual mode, it settles to a stand.)", parent=win):
            restart()

    def restart():
        global RESTART_REQUESTED
        RESTART_REQUESTED = True
        win.destroy()
        if on_restart is not None:
            on_restart()

    def do_restore():
        try:
            restore_previous()
        except Exception as e:
            say("ERROR: {}".format(e))
            return
        say("Restored: " + describe_info(read_info(CODE_DIR)))
        ask_restart()

    def do_builtin():
        try:
            use_builtin()
        except Exception as e:
            say("ERROR: {}".format(e))
            return
        say("Switched to the built-in code (the download was kept as the previous version).")
        ask_restart()

    ttk.Button(btns, text="Check", command=do_check).pack(side="left")
    ttk.Button(btns, text="Fetch and install", command=do_fetch).pack(side="left", padx=6)
    ttk.Button(btns, text="Restore previous", command=do_restore).pack(side="left")
    ttk.Button(btns, text="Use built-in code", command=do_builtin).pack(side="left", padx=6)
    ttk.Button(btns, text="Close", command=win.destroy).pack(side="right")

    for e in STARTUP_ERRORS:
        say(e)
    link_ent.focus_set()
    if standalone:
        win.mainloop()
    return win


# ---------------------------------------------------------------------------
# start-up
# ---------------------------------------------------------------------------

def _purge(folder):
    for name in list(sys.modules):
        if name in ("__main__", "apex_launcher"):
            continue
        mod = sys.modules.get(name)
        f = getattr(mod, "__file__", None) or ""
        if name in APP_MODULES or name.startswith("ax_") or \
                (f and os.path.abspath(f).startswith(os.path.abspath(folder) + os.sep)):
            del sys.modules[name]
    while folder in sys.path:
        sys.path.remove(folder)


def _run_from(label, folder):
    _purge(folder)
    for d in (CODE_DIR, BUILTIN_DIR):
        _purge(d)
    sys.path.insert(0, folder)
    importlib.invalidate_caches()
    CURRENT.update(label=label, dir=folder, info=read_info(folder) if label == "downloaded" else None,
                   mainloop_started=False)
    mod = importlib.import_module("apex_station")
    mod.main()


def _show_error(title, text):
    try:
        import tkinter as tk
        from tkinter import messagebox
        r = tk.Tk()
        r.withdraw()
        messagebox.showerror(title, text, parent=r)
        r.destroy()
    except Exception:
        pass


def _restart():
    args = [a for a in sys.argv[1:] if a not in ("--update", "--builtin")]
    cmd = [sys.executable] + args if FROZEN else [sys.executable, os.path.abspath(__file__)] + args
    # PyInstaller 6.9+: a relaunched copy of a onefile .exe must unpack its own
    # files; otherwise it reuses this process's _MEI folder, which is deleted
    # as this process exits ("No such file ... _MEI...").
    env = dict(os.environ)
    env["PYINSTALLER_RESET_ENVIRONMENT"] = "1"
    kw = {"env": env}
    if sys.platform == "win32":
        kw["creationflags"] = 0x00000008 | 0x00000200   # DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP
    subprocess.Popen(cmd, cwd=APP_DIR, close_fds=True, **kw)


def main():
    sys.modules.setdefault("apex_launcher", sys.modules[__name__])
    args = sys.argv[1:]
    if "--update" in args:
        open_update_window(None)
        if RESTART_REQUESTED:
            _restart()
        return

    order = []
    if "--builtin" not in args and os.path.isfile(os.path.join(CODE_DIR, ENTRY_FILE)):
        order.append(("downloaded", CODE_DIR))
    order.append(("built-in", BUILTIN_DIR))

    for label, folder in order:
        try:
            _run_from(label, folder)
            break
        except SystemExit:
            raise
        except Exception:
            tb = traceback.format_exc()
            log("{} code failed: {}".format(label, tb))
            if CURRENT.get("mainloop_started"):
                break          # it ran and then hit an error on the way out: do not start again
            if label == "downloaded":
                short = tb.strip().splitlines()[-1]
                STARTUP_ERRORS.append("The downloaded code failed to start: " + short)
                _show_error("APEX Mission Control", "The downloaded code failed to start:\n\n{}\n\n"
                            "Running the built-in code instead. Open Update to fetch a fixed "
                            "version, restore the previous one, or switch to built-in.\n\n"
                            "Details are in updater_log.txt".format(short))
                continue
            _show_error("APEX Mission Control", "APEX Mission Control could not start:\n\n{}".format(tb[-1500:]))
            return
    if RESTART_REQUESTED:
        _restart()


if __name__ == "__main__":
    main()
