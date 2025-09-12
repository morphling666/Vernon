from omni.isaac.kit import SimulationApp
import omni.physx as _physx
from omni.physx import get_physx_interface
import omni.usd as _usd
from pxr import Usd, UsdPhysics, Gf
import numpy as np

# Launch the simulation
simulation_app = SimulationApp({"headless": True})

# Get the stage
stage = _usd.get_context().get_stage()

# Load the robot USD
robot_path = "C:/project/LeggedLab/source/isaaclab_assets/data/Props/RioFU3/riofu.usd"
stage.GetRootLayer().ImportFromSdfAsset(robot_path)

# Get PhysX interface
physx = get_physx_interface()


# Function to print mass and inertia for a prim
def print_rigid_body_properties(prim):
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        rb = UsdPhysics.RigidBodyAPI(prim)
        mass = rb.GetMassAttr().Get()
        inertia = rb.GetMassSpaceInertiaTensorAttr().Get()
        print(f"\nPrim: {prim.GetPath()}")
        print(f"Mass: {mass}")
        print(f"Inertia Tensor: {inertia}")


# Function to print joint properties
def print_joint_properties(prim):
    if prim.IsA(UsdPhysics.Joint):
        joint = UsdPhysics.Joint(prim)
        print(f"\nJoint: {prim.GetPath()}")
        print(f"Type: {joint.GetJointType()}")
        if joint.GetJointType() == "revolute":
            axis = joint.GetAxisAttr().Get()
            print(f"Axis: {axis}")


# Traverse all prims
print("=== Rigid Body Properties ===")
for prim in stage.Traverse():
    print_rigid_body_properties(prim)

print("\n=== Joint Properties ===")
for prim in stage.Traverse():
    print_joint_properties(prim)

# Close the simulation
simulation_app.close()
