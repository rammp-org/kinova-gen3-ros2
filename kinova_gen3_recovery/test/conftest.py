# Lets `pytest kinova_gen3_recovery/test` import the package from the source
# tree, without colcon or rclpy. The tests of node.py need rclpy and skip
# themselves without it.
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
