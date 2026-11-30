"""Off-board 3D Gaussian Splatting mapper for uncertainty-guided exploration.

Layout (docs/3dgs_design.md §3):
  core/     model, training loop, keyframe rule, GauSS-MI reliability, view scoring,
            metrics. No ROS and no networking imports.
  offline/  bag -> run package export, ICP alignment, the retrain entry point (NRP).
  online/   the planning session and the transport interface it talks through.
"""

__version__ = '0.1.0'
