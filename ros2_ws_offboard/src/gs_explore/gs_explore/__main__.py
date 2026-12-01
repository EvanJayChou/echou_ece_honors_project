"""`python -m gs_explore ...` — same as the `gs-explore` console script.

The NRP image uses this form: with the ROS-style setup.cfg, pip installs the console
script under lib/gs_explore/, which is not on PATH.
"""

from gs_explore.cli import main

raise SystemExit(main())
