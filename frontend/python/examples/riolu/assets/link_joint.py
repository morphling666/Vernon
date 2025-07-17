import numpy as np


class Link:

    def __init__(self, name, com, geo_origin):
        self.name = name
        self.com = np.array(com)
        self.geo_origin = np.array(geo_origin)
        self.relative_origin = None


class Joint:

    def __init__(self, name, child, parent, origin, axis):
        self.name = name
        self.child = child
        self.parent = parent
        self.origin = np.array(origin)
        self.axis = np.array(axis)
        self.relative_origin = None


def calc_relative_link_origin(parent_joint: Joint, child_link: Link):
    return child_link.com - parent_joint.origin


def calc_relative_joint_origin(parent_joint: Joint, child_joint: Joint):
    return child_joint.origin - parent_joint.origin


link_dict = {}
link_dict["left_ankle"] = Link(name="left_ankle",
                               com=[0.054998, 0.001363, 0.012392],
                               geo_origin=[0, 0, 0])

link_dict["left_calf"] = Link(name="left_calf",
                              com=[0.055271, 0.017374, 0.053444],
                              geo_origin=[0, 0, 0])

link_dict["left_thigh"] = Link(name="left_thigh",
                               com=[0.053226, 0.007481, 0.118591],
                               geo_origin=[0, 0, 0])

link_dict["left_hip_roll"] = Link(name="left_hip_roll",
                                  com=[0.058878, 0.0037598, 0.169715],
                                  geo_origin=[0, 0, 0])

link_dict["left_hip_pitch"] = Link(name="left_hip_pitch",
                                   com=[0.049827, 0.007584, 0.223676],
                                   geo_origin=[0, 0, 0])

link_dict["base_link"] = Link(name="base_link",
                              com=[0, 0.005528, 0.252289],
                              geo_origin=[0, 0, 0])

link_dict["right_ankle"] = Link(name="right_ankle",
                                com=[-0.054998, 0.001363, 0.012392],
                                geo_origin=[0, 0, 0])

link_dict['right_calf'] = Link(name="right_calf",
                               com=[-0.055271, 0.017374, 0.053444],
                               geo_origin=[0, 0, 0])

link_dict['right_thigh'] = Link(name="right_thigh",
                                com=[-0.053226, 0.007481, 0.118591],
                                geo_origin=[0, 0, 0])

link_dict['right_hip_roll'] = Link(name="right_hip_roll",
                                   com=[-0.058878, 0.0037598, 0.169715],
                                   geo_origin=[0, 0, 0])

link_dict['right_hip_pitch'] = Link(name="right_hip_pitch",
                                    com=[-0.049827, 0.007584, 0.223676],
                                    geo_origin=[0, 0, 0])

joint_dict = {}

joint_dict['left_ankle'] = Joint(name="left_ankle",
                                 child="left_ankle",
                                 parent="left_calf",
                                 origin=[0.055, 0.018, 0.037],
                                 axis=[1, 0, 0])

joint_dict['left_knee'] = Joint(name="left_knee",
                                child="left_calf",
                                parent="left_thigh",
                                origin=[0.055, 0.0078, 0.0935],
                                axis=[1, 0, 0])

joint_dict['left_hip_yaw'] = Joint(name="left_hip_yaw",
                                   child="left_thigh",
                                   parent="left_hip_roll",
                                   origin=[0.055, 0.006, 0.157],
                                   axis=[0, 0, 1])

joint_dict['left_hip_roll'] = Joint(name="left_hip_roll",
                                    child="left_hip_roll",
                                    parent="left_hip_pitch",
                                    origin=[0.055, 0.0075, 0.1985],
                                    axis=[1, 0, 0])

joint_dict['left_hip_pitch'] = Joint(name="left_hip_pitch",
                                     child="left_hip_pitch",
                                     parent="base_link",
                                     origin=[0.017131, 0.001856, 0.233656],
                                     axis=[0, 1, 0])

joint_dict['right_ankle'] = Joint(name="right_ankle",
                                  child="right_ankle",
                                  parent="right_calf",
                                  origin=[-0.055, 0.018, 0.037],
                                  axis=[1, 0, 0])

joint_dict['right_knee'] = Joint(name="right_knee",
                                 child="right_calf",
                                 parent="right_thigh",
                                 origin=[-0.055, 0.0078, 0.0935],
                                 axis=[1, 0, 0])

joint_dict['right_hip_yaw'] = Joint(name="right_hip_yaw",
                                    child="right_thigh",
                                    parent="right_hip_roll",
                                    origin=[-0.055, 0.006, 0.157],
                                    axis=[0, 0, 1])

joint_dict['right_hip_roll'] = Joint(name="right_hip_roll",
                                     child="right_hip_roll",
                                     parent="right_hip_pitch",
                                     origin=[-0.055, 0.0075, 0.1985],
                                     axis=[1, 0, 0])

joint_dict['right_hip_pitch'] = Joint(name="right_hip_pitch",
                                      child="right_hip_pitch",
                                      parent="base_link",
                                      origin=[-0.017131, 0.001856, 0.233656],
                                      axis=[0, 1, 0])

for link_name, link in link_dict.items():
    # Find the joint where this link is the child
    parent_joint = None
    for joint in joint_dict.values():
        if joint.child == link_name:
            parent_joint = joint
            break
    if parent_joint is not None:
        link.relative_origin = calc_relative_link_origin(parent_joint, link)
        print(f"link:{link.name}, link relative origin={link.relative_origin}")

# Calculate relative origins for joints (except those whose parent is base_link)
for joint_name, joint in joint_dict.items():
    # Find the parent joint (the joint whose child is this joint's parent)
    parent_joint = None
    for j in joint_dict.values():
        if j.child == joint.parent:
            parent_joint = j
            break
    if parent_joint is not None:
        joint.relative_origin = calc_relative_joint_origin(parent_joint, joint)
        print(
            f"joint:{joint.name}, joint relative origin={joint.relative_origin}"
        )
