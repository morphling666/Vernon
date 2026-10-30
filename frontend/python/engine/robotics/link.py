import numpy as np
from engine.serializer import ParamField


class Link:
    name = ParamField(default="", ui="Text")
    center_of_mass = ParamField(default=np.zeros(3), ui="Text")
    mass = ParamField(default=0.0, ui="Text")
    inertia = ParamField(default=np.zeros(3), ui="Text")
