"""
Gymnasium environment for the UR5e ping-pong bounce task.

"""

import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces

MODEL_XML_PATH = "models/scenes/ur5e_ball_scene.xml"

class BouncePaddleEnv(gym.Env):
    pass