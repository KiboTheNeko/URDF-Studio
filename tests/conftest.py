import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
ARM = os.path.join(ROOT, "sample_robot", "arm_demo.urdf")
BROKEN = os.path.join(ROOT, "sample_robot", "URDF_Convert_Body_with_leg.urdf")
