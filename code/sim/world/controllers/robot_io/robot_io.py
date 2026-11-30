"""Webots project entry point; robot controller implementation lives with the robot."""
from pathlib import Path
import runpy

controller = Path(__file__).resolve().parents[3] / 'robot/controllers/robot_io/robot_io.py'
runpy.run_path(str(controller), run_name='__main__')
