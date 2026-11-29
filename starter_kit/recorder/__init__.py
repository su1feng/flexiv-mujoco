"""Part 3 recorder, task-process side.

``rdk_capture`` polls ``robot.states()`` and keeps what Studio estimates (external wrench,
joint torques, TCP velocity) at the stream's native rate; the 1 kHz ground truth is taken by
the bridge itself (``sim_bridges/bridge_recorder.py``) over IPC. Both files share ``t_wall``.
"""

from .downsample import rate_stats, recording_stats, write_1khz  # noqa: F401
from .rdk_capture import RdkCapture  # noqa: F401

__all__ = ["RdkCapture", "rate_stats", "recording_stats", "write_1khz"]
