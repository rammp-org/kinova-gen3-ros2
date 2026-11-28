# Lets `pytest kinova_gen3_recovery/test` import the package from the source
# tree, without colcon or rclpy. Only health.py and engine.py are tested here;
# node.py needs rclpy and is never imported by the tests.
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
