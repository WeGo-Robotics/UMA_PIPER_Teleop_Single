# This PC has ros-humble-pinocchio (built for numpy 1.x) under /opt/ros on PYTHONPATH, which shadows this env's
# pinocchio 3.2.0 and crashes with numpy 2. Move this env's site-packages ahead of PYTHONPATH (conda python only).
import sys, sysconfig
_p = sysconfig.get_paths()["purelib"]
if _p in sys.path:
    sys.path.remove(_p)
sys.path.insert(1 if sys.path and sys.path[0] == "" else 0, _p)
