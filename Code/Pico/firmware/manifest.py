# Frozen into the UF2 by firmware/build.sh. Paths are relative to this file.
include("$(PORT_DIR)/boards/manifest.py")
module("main.py")
for _f in ("pico_main.py", "motor_control.py", "mcp3208.py",
           "current_sense.py", "contact_detect.py", "touchdown_learn.py"):
    module(_f, base_path="..")
