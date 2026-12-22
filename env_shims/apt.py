"""Minimal shim for the OS package ``python3-apt``.

Upstream ``clearpath_generator_common.param.platform`` imports ``apt.Cache`` at
module import time and only uses it for real-hardware firmware version checks.
In simulation (``use_sim_time=True``) ``Cache`` is never instantiated, so this
placeholder is enough to run the pinned Clearpath generators in the RoboStack
conda environment (which does not ship python3-apt).
"""


class Cache:  # pragma: no cover - real-hardware path only
    def __init__(self, *args, **kwargs):
        raise RuntimeError(
            "python3-apt is not installed in this RoboStack environment; "
            "apt.Cache is only needed for real-hardware firmware checks"
        )
