"""APEX Mission Control for Windows. Run through apex_launcher.py (or the .exe);
running this file directly also works."""

import sys


def main():
    if sys.platform == "win32":
        import ctypes
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(1)    # sharp text on scaled displays
        except Exception:
            pass
        try:
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("APEX.MissionControl")
        except Exception:
            pass
    from ax_app import App
    app = App()
    launcher = sys.modules.get("apex_launcher")
    if launcher is not None:
        launcher.CURRENT["mainloop_started"] = True
    app.mainloop()


if __name__ == "__main__":
    main()
