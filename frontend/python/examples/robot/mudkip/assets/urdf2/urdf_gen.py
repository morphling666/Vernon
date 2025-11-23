from engine.robotics.joint import deg_to_radian
import argparse
import numpy as np
import xml.etree.ElementTree as ET
import xml.dom.minidom

########################################
####         joints info            ####
########################################
joints_origin = {}
joints_origin["right_front_knee"] = np.array([0.055, -0.08, -0.084])
joints_origin["right_front_hip_pitch"] = np.array([0.055, -0.08, -0.02])
joints_origin["right_front_hip_roll"] = np.array([0.055, -0.02, -0.02])

joints_origin["right_back_knee"] = np.array([-0.08, -0.078, -0.084])
joints_origin["right_back_hip_pitch"] = np.array([-0.08, -0.078, -0.026])
joints_origin["right_back_hip_roll"] = np.array([-0.08, -0.018, -0.026])

joints_origin["left_front_knee"] = np.array([0.055, 0.08, -0.084])
joints_origin["left_front_hip_pitch"] = np.array([0.055, 0.08, -0.02])
joints_origin["left_front_hip_roll"] = np.array([0.055, 0.02, -0.02])

joints_origin["left_back_knee"] = np.array([-0.08, 0.078, -0.084])
joints_origin["left_back_hip_pitch"] = np.array([-0.08, 0.078, -0.026])
joints_origin["left_back_hip_roll"] = np.array([-0.08, 0.018, -0.026])

joints_origin["tail_bone"] = np.array([-0.145, 0.0, -0.045])
joints_origin["neck"] = np.array([0.04, 0.0, 0.05])

# dummy data for toe joints
joints_origin["right_front_toe"] = np.array([0.055, -0.08, -0.144])
joints_origin["right_back_toe"] = np.array([-0.08, -0.078, -0.144])
joints_origin["left_front_toe"] = np.array([0.055, 0.08, -0.144])
joints_origin["left_back_toe"] = np.array([-0.08, 0.078, -0.144])

########################################
####         links info            ####
########################################
links_info = {}
links_info["com"] = {}
links_info["mass"] = {}
links_info["inertia"] = {}
links_info["com"]["right_front_calf"] = np.array([53.106, -80.00, -115.703
                                                 ]) * 1e-3
# scale value: 39.0g
links_info["mass"]["right_front_calf"] = 0.039
# ixx, iyy, izz, ixy, ixz, iyz
links_info["inertia"]["right_front_calf"] = np.array(
    [78661.079, 67726.834, 61856.211, 0.068, -1151.201, -0.294]) * 1e-9

links_info["com"]["right_front_thigh"] = np.array([54.129, -80.006, -41.245
                                                  ]) * 1e-3
# scale value: 97.3g
links_info["mass"]["right_front_thigh"] = 0.0973
links_info["inertia"]["right_front_thigh"] = np.array(
    [55082.753, 43145.293, 73140.779, -0.622, -562.559, 56.613]) * 1e-9

links_info["com"]["right_front_hip"] = np.array([52.724, -53.58, 0.427]) * 1e-3
# scale value: 87.8g
links_info["mass"]["right_front_hip"] = 0.0878
links_info["inertia"]["right_front_hip"] = np.array(
    [51753.015, 38800.196, 54910.973, 895.234, -862.834, 17325.63]) * 1e-9

links_info["com"]["right_back_calf"] = np.array([-81.512, -78.00, -114.915
                                                ]) * 1e-3
# scale value: 37.6g
links_info["mass"]["right_back_calf"] = 0.0376
# ixx, iyy, izz, ixy, ixz, iyz
links_info["inertia"]["right_back_calf"] = np.array(
    [76901.639, 63892.677, 57651.594, 0.275, -1135.117, -0.243]) * 1e-9

links_info["com"]["right_back_thigh"] = np.array([-80.537, -78.005, -44.105
                                                 ]) * 1e-3
# scale value: 91.5g
links_info["mass"]["right_back_thigh"] = 0.0915
links_info["inertia"]["right_back_thigh"] = np.array(
    [42375.173, 30696.365, 56466.693, 0.345, -318.842, 61.59]) * 1e-9

links_info["com"]["right_back_hip"] = np.array([-77.75, -53.012, -4.842]) * 1e-3
# scale value: 92.3g
links_info["mass"]["right_back_hip"] = 0.0923
links_info["inertia"]["right_back_hip"] = np.array(
    [53038.68, 37625.266, 54258.873, 1951.248, -1212.111, 18490.726]) * 1e-9

links_info["com"]["left_front_calf"] = np.array([53.106, 80.00, -115.703
                                                ]) * 1e-3
# scale value: 39.0g
links_info["mass"]["left_front_calf"] = 0.039
# ixx, iyy, izz, ixy, ixz, iyz
links_info["inertia"]["left_front_calf"] = np.array(
    [78661.079, 67726.834, 61856.211, -0.068, -1151.201, 0.294]) * 1e-9

links_info["com"]["left_front_thigh"] = np.array([54.129, 80.006, -41.244
                                                 ]) * 1e-3
# scale value: 97.3g
links_info["mass"]["left_front_thigh"] = 0.0973
links_info["inertia"]["left_front_thigh"] = np.array(
    [55089.528, 43146.887, 73146.887, -0.974, -562.673, -56.477]) * 1e-9

links_info["com"]["left_front_hip"] = np.array([52.727, 53.58, 0.425]) * 1e-3
# scale value: 87.8g
links_info["mass"]["left_front_hip"] = 0.0878
links_info["inertia"]["left_front_hip"] = np.array(
    [51758.736, 38800.208, 54913.242, -897.229, -860.14, -17325.896]) * 1e-9

links_info["com"]["left_back_calf"] = np.array([-81.512, 78.00, -114.915
                                               ]) * 1e-3
# scale value: 37.6g
links_info["mass"]["left_back_calf"] = 0.0376
# ixx, iyy, izz, ixy, ixz, iyz
links_info["inertia"]["left_back_calf"] = np.array(
    [76901.639, 63892.677, 57651.594, -0.275, -1135.117, 0.243]) * 1e-9

links_info["com"]["left_back_thigh"] = np.array([-80.537, 78.004, -44.106
                                                ]) * 1e-3
# scale value: 91.5g
links_info["mass"]["left_back_thigh"] = 0.0915
links_info["inertia"]["left_back_thigh"] = np.array(
    [42365.631, 30693.324, 56459.293, -0.259, -318.696, -60.631]) * 1e-9

links_info["com"]["left_back_hip"] = np.array([-77.751, 53.016, -4.841]) * 1e-3
# scale value: 92.3g
links_info["mass"]["left_back_hip"] = 0.0923
links_info["inertia"]["left_back_hip"] = np.array(
    [53041.332, 37619.968, 54261.255, -1950.448, -1211.579, -18491.088]) * 1e-9

links_info["com"]["tail"] = np.array([-228.896, 0.001, -10.007]) * 1e-3
# scale value: 113.2g
links_info["mass"]["tail"] = 0.1132
links_info["inertia"]["tail"] = np.array(
    [899700, 1538000, 663800, -33.63, 365800, 8.056]) * 1e-9

links_info["com"]["base_link"] = np.array([-10.582, 0.00, -33.90]) * 1e-3
# scale value: 225.9g + 4*61.3
links_info["mass"]["base_link"] = 0.4711
links_info["inertia"]["base_link"] = np.array(
    [1562000, 4192000, 3310000, -4.585, -278900, -17.929]) * 1e-9

links_info["com"]["head"] = np.array([56.172, 0.007, 158.761]) * 1e-3
# scale value: 545.0g
links_info["mass"]["head"] = 0.545
links_info["inertia"]["head"] = np.array(
    [11340000, 6250000, 9335000, 1676.333, -760000, 1676.333]) * 1e-9

# dummy data for toe links
links_info["com"]["right_front_toe"] = np.array([0.055, -0.08, -0.144])
links_info["mass"]["right_front_toe"] = 0.001
links_info["inertia"]["right_front_toe"] = np.array([1000, 1000, 1000, 0, 0, 0
                                                    ]) * 1e-9

links_info["com"]["right_back_toe"] = np.array([-0.08, -0.078, -0.144])
links_info["mass"]["right_back_toe"] = 0.001
links_info["inertia"]["right_back_toe"] = np.array([1000, 1000, 1000, 0, 0, 0
                                                   ]) * 1e-9

links_info["com"]["left_front_toe"] = np.array([0.055, 0.08, -0.144])
links_info["mass"]["left_front_toe"] = 0.001
links_info["inertia"]["left_front_toe"] = np.array([1000, 1000, 1000, 0, 0, 0
                                                   ]) * 1e-9

links_info["com"]["left_back_toe"] = np.array([-0.08, 0.078, -0.144])
links_info["mass"]["left_back_toe"] = 0.001
links_info["inertia"]["left_back_toe"] = np.array([1000, 1000, 1000, 0, 0, 0
                                                  ]) * 1e-9


def get_foot_joints(enable_toe: bool = False):
    feet = []
    prefix = ["right_front", "right_back", "left_front", "left_back"]
    for i in range(4):
        knee_name = prefix[i] + "_knee"
        calf_name = prefix[i] + "_calf"
        thigh_name = prefix[i] + "_thigh"
        hip_name = prefix[i] + "_hip"
        hip_pitch_name = prefix[i] + "_hip_pitch"
        hip_roll_name = prefix[i] + "_hip_roll"

        knee = {}
        knee["name"] = knee_name
        knee["type"] = "revolute"
        knee[
            "origin"] = joints_origin[knee_name] - joints_origin[hip_pitch_name]
        knee["parent"] = thigh_name
        knee["child"] = calf_name
        knee["axis"] = [0, 1, 0]
        knee["limit"] = {}
        knee["limit"]["lower"] = deg_to_radian(-90)
        knee["limit"]["upper"] = deg_to_radian(90)
        knee["limit"]["effort"] = 200
        knee["limit"]["velocity"] = 100

        hip_pitch = {}
        hip_pitch["name"] = hip_pitch_name
        hip_pitch["type"] = "revolute"
        hip_pitch["origin"] = joints_origin[hip_pitch_name] - joints_origin[
            hip_roll_name]
        hip_pitch["parent"] = hip_name
        hip_pitch["child"] = thigh_name
        hip_pitch["axis"] = [0, 1, 0]
        hip_pitch["limit"] = {}
        hip_pitch["limit"]["lower"] = deg_to_radian(-90)
        hip_pitch["limit"]["upper"] = deg_to_radian(90)
        hip_pitch["limit"]["effort"] = 200
        hip_pitch["limit"]["velocity"] = 100

        hip_roll = {}
        hip_roll["name"] = hip_roll_name
        hip_roll["type"] = "revolute"
        hip_roll["origin"] = joints_origin[hip_roll_name]
        hip_roll["parent"] = "base_link"
        hip_roll["child"] = hip_name
        hip_roll["axis"] = [1, 0, 0]
        hip_roll["limit"] = {}
        if "right" in hip_roll_name:
            hip_roll["limit"]["lower"] = deg_to_radian(-30)
            hip_roll["limit"]["upper"] = deg_to_radian(5)
        elif "left" in hip_roll_name:
            hip_roll["limit"]["lower"] = deg_to_radian(-5)
            hip_roll["limit"]["upper"] = deg_to_radian(30)
        hip_roll["limit"]["effort"] = 200
        hip_roll["limit"]["velocity"] = 100
        feet.append(knee)
        feet.append(hip_pitch)
        feet.append(hip_roll)
        # enable when doing motion retarget
        if enable_toe:
            toe_name = prefix[i] + "_toe"
            toe = {}
            toe["name"] = toe_name
            toe["type"] = "fixed"
            toe["origin"] = joints_origin[toe_name] - joints_origin[knee_name]
            toe["parent"] = calf_name
            toe["child"] = toe_name
            feet.append(toe)

    return feet


def get_joints(remove_head_tail: bool = False, enable_toe: bool = False):
    joints = []
    joints += get_foot_joints(enable_toe)
    tail_bone = {}
    tail_bone["name"] = "tail_bone"
    tail_bone["type"] = "revolute"
    tail_bone["origin"] = joints_origin["tail_bone"]
    tail_bone["parent"] = "base_link"
    tail_bone["child"] = "tail"
    tail_bone["axis"] = [0, 0, 1]
    tail_bone["limit"] = {}
    tail_bone["limit"]["lower"] = deg_to_radian(-30)
    tail_bone["limit"]["upper"] = deg_to_radian(30)
    tail_bone["limit"]["effort"] = 200
    tail_bone["limit"]["velocity"] = 100

    neck = {}
    neck["name"] = "neck"
    neck["type"] = "revolute"
    neck["origin"] = joints_origin["neck"]
    neck["parent"] = "base_link"
    neck["child"] = "head"
    neck["axis"] = [0, 1, 0]
    neck["limit"] = {}
    neck["limit"]["lower"] = deg_to_radian(-5)
    neck["limit"]["upper"] = deg_to_radian(20)
    neck["limit"]["effort"] = 200
    neck["limit"]["velocity"] = 100

    if not remove_head_tail:
        joints.append(tail_bone)
        joints.append(neck)

    return joints


def get_foot_links(enable_toe: bool = False):
    feet = []
    prefix = ["right_front", "right_back", "left_front", "left_back"]
    for i in range(4):
        calf_name = prefix[i] + "_calf"
        thigh_name = prefix[i] + "_thigh"
        hip_name = prefix[i] + "_hip"
        calf = {}
        calf["name"] = calf_name
        calf["inertial"] = {}
        calf["inertial"]["origin"] = links_info["com"][
            calf_name] - joints_origin[prefix[i] + "_knee"]
        calf["inertial"]["mass"] = links_info["mass"][calf_name]
        calf["inertial"]["inertia"] = {}
        calf["inertial"]["inertia"]["ixx"] = links_info["inertia"][calf_name][0]
        calf["inertial"]["inertia"]["iyy"] = links_info["inertia"][calf_name][1]
        calf["inertial"]["inertia"]["izz"] = links_info["inertia"][calf_name][2]
        calf["inertial"]["inertia"]["ixy"] = links_info["inertia"][calf_name][3]
        calf["inertial"]["inertia"]["ixz"] = links_info["inertia"][calf_name][4]
        calf["inertial"]["inertia"]["iyz"] = links_info["inertia"][calf_name][5]
        calf["visual"] = {}
        calf["visual"]["origin"] = np.array(
            [0, 0, 0]) - joints_origin[prefix[i] + "_knee"]
        calf["visual"]["geometry"] = {}
        calf["visual"]["geometry"]["type"] = "mesh"
        calf["visual"]["geometry"]["filename"] = "meshes/" + calf_name + ".stl"

        calf["collision"] = {}
        calf["collision"]["origin"] = np.array(
            [0, 0, 0]) - joints_origin[prefix[i] + "_knee"]
        calf["collision"]["geometry"] = {}
        calf["collision"]["geometry"]["type"] = "mesh"
        calf["collision"]["geometry"][
            "filename"] = "meshes/" + calf_name + ".stl"

        thigh = {}
        thigh["name"] = thigh_name
        thigh["inertial"] = {}
        thigh["inertial"]["origin"] = links_info["com"][
            thigh_name] - joints_origin[prefix[i] + "_hip_pitch"]
        thigh["inertial"]["mass"] = links_info["mass"][thigh_name]
        thigh["inertial"]["inertia"] = {}
        thigh["inertial"]["inertia"]["ixx"] = links_info["inertia"][thigh_name][
            0]
        thigh["inertial"]["inertia"]["iyy"] = links_info["inertia"][thigh_name][
            1]
        thigh["inertial"]["inertia"]["izz"] = links_info["inertia"][thigh_name][
            2]
        thigh["inertial"]["inertia"]["ixy"] = links_info["inertia"][thigh_name][
            3]
        thigh["inertial"]["inertia"]["ixz"] = links_info["inertia"][thigh_name][
            4]
        thigh["inertial"]["inertia"]["iyz"] = links_info["inertia"][thigh_name][
            5]
        thigh["visual"] = {}
        thigh["visual"]["origin"] = np.array(
            [0, 0, 0]) - joints_origin[prefix[i] + "_hip_pitch"]
        thigh["visual"]["geometry"] = {}
        thigh["visual"]["geometry"]["type"] = "mesh"
        thigh["visual"]["geometry"][
            "filename"] = "meshes/" + thigh_name + ".stl"

        thigh["collision"] = {}
        thigh["collision"]["origin"] = np.array(
            [0, 0, 0]) - joints_origin[prefix[i] + "_hip_pitch"]
        thigh["collision"]["geometry"] = {}
        thigh["collision"]["geometry"]["type"] = "mesh"
        thigh["collision"]["geometry"][
            "filename"] = "meshes/" + thigh_name + ".stl"

        hip = {}
        hip["name"] = hip_name
        hip["inertial"] = {}
        hip["inertial"]["origin"] = links_info["com"][hip_name] - joints_origin[
            prefix[i] + "_hip_roll"]
        hip["inertial"]["mass"] = links_info["mass"][hip_name]
        hip["inertial"]["inertia"] = {}
        hip["inertial"]["inertia"]["ixx"] = links_info["inertia"][hip_name][0]
        hip["inertial"]["inertia"]["iyy"] = links_info["inertia"][hip_name][1]
        hip["inertial"]["inertia"]["izz"] = links_info["inertia"][hip_name][2]
        hip["inertial"]["inertia"]["ixy"] = links_info["inertia"][hip_name][3]
        hip["inertial"]["inertia"]["ixz"] = links_info["inertia"][hip_name][4]
        hip["inertial"]["inertia"]["iyz"] = links_info["inertia"][hip_name][5]
        hip["visual"] = {}
        hip["visual"]["origin"] = np.array(
            [0, 0, 0]) - joints_origin[prefix[i] + "_hip_roll"]
        hip["visual"]["geometry"] = {}
        hip["visual"]["geometry"]["type"] = "mesh"
        hip["visual"]["geometry"]["filename"] = "meshes/" + hip_name + ".stl"

        hip["collision"] = {}
        hip["collision"]["origin"] = np.array(
            [0, 0, 0]) - joints_origin[prefix[i] + "_hip_roll"]
        hip["collision"]["geometry"] = {}
        hip["collision"]["geometry"]["type"] = "mesh"
        hip["collision"]["geometry"]["filename"] = "meshes/" + hip_name + ".stl"

        feet.append(calf)
        feet.append(thigh)
        feet.append(hip)
        # enable toe when doing motion retargeting
        if enable_toe:
            toe_name = prefix[i] + "_toe"
            toe = {}
            toe["name"] = toe_name
            toe["inertial"] = {}
            toe["inertial"]["origin"] = links_info["com"][
                toe_name] - joints_origin[prefix[i] + "_toe"]
            toe["inertial"]["mass"] = links_info["mass"][toe_name]
            toe["inertial"]["inertia"] = {}
            toe["inertial"]["inertia"]["ixx"] = links_info["inertia"][toe_name][
                0]
            toe["inertial"]["inertia"]["iyy"] = links_info["inertia"][toe_name][
                1]
            toe["inertial"]["inertia"]["izz"] = links_info["inertia"][toe_name][
                2]
            toe["inertial"]["inertia"]["ixy"] = links_info["inertia"][toe_name][
                3]
            toe["inertial"]["inertia"]["ixz"] = links_info["inertia"][toe_name][
                4]
            toe["inertial"]["inertia"]["iyz"] = links_info["inertia"][toe_name][
                5]
            toe["visual"] = {}
            toe["visual"]["origin"] = toe["inertial"]["origin"]
            toe["visual"]["geometry"] = {}
            toe["visual"]["geometry"]["type"] = "sphere"
            toe["visual"]["geometry"]["radius"] = 0.02

            toe["collision"] = {}
            toe["collision"]["origin"] = toe["inertial"]["origin"]
            toe["collision"]["geometry"] = {}
            toe["collision"]["geometry"]["type"] = "sphere"
            toe["collision"]["geometry"]["radius"] = 0.02
            feet.append(toe)
    return feet


def get_links(remove_head_tail: bool = False, enable_toe: bool = False):
    links = []
    links += get_foot_links(enable_toe)
    tail_name = "tail"
    tail = {}
    tail["name"] = tail_name
    tail["inertial"] = {}
    tail["inertial"][
        "origin"] = links_info["com"][tail_name] - joints_origin["tail_bone"]
    tail["inertial"]["mass"] = links_info["mass"][tail_name]
    tail["inertial"]["inertia"] = {}
    tail["inertial"]["inertia"]["ixx"] = links_info["inertia"][tail_name][0]
    tail["inertial"]["inertia"]["iyy"] = links_info["inertia"][tail_name][1]
    tail["inertial"]["inertia"]["izz"] = links_info["inertia"][tail_name][2]
    tail["inertial"]["inertia"]["ixy"] = links_info["inertia"][tail_name][3]
    tail["inertial"]["inertia"]["ixz"] = links_info["inertia"][tail_name][4]
    tail["inertial"]["inertia"]["iyz"] = links_info["inertia"][tail_name][5]
    tail["visual"] = {}
    tail["visual"]["origin"] = np.array([0, 0, 0]) - joints_origin["tail_bone"]
    tail["visual"]["geometry"] = {}
    tail["visual"]["geometry"]["type"] = "mesh"
    tail["visual"]["geometry"]["filename"] = "meshes/" + tail_name + ".stl"

    tail["collision"] = {}
    tail["collision"]["origin"] = np.array([0, 0, 0
                                           ]) - joints_origin["tail_bone"]
    tail["collision"]["geometry"] = {}
    tail["collision"]["geometry"]["type"] = "mesh"
    tail["collision"]["geometry"]["filename"] = "meshes/" + tail_name + ".stl"

    body_name = "base_link"
    body = {}
    body["name"] = body_name
    body["inertial"] = {}
    body["inertial"]["origin"] = links_info["com"][body_name]
    body["inertial"]["mass"] = links_info["mass"][body_name]
    body["inertial"]["inertia"] = {}
    body["inertial"]["inertia"]["ixx"] = links_info["inertia"][body_name][0]
    body["inertial"]["inertia"]["iyy"] = links_info["inertia"][body_name][1]
    body["inertial"]["inertia"]["izz"] = links_info["inertia"][body_name][2]
    body["inertial"]["inertia"]["ixy"] = links_info["inertia"][body_name][3]
    body["inertial"]["inertia"]["ixz"] = links_info["inertia"][body_name][4]
    body["inertial"]["inertia"]["iyz"] = links_info["inertia"][body_name][5]
    body["visual"] = {}
    body["visual"]["origin"] = [0, 0, 0]
    body["visual"]["geometry"] = {}
    body["visual"]["geometry"]["type"] = "mesh"
    body["visual"]["geometry"]["filename"] = "meshes/" + body_name + ".stl"

    body["collision"] = {}
    body["collision"]["origin"] = [0, 0, 0]
    body["collision"]["geometry"] = {}
    body["collision"]["geometry"]["type"] = "mesh"
    body["collision"]["geometry"]["filename"] = "meshes/" + body_name + ".stl"

    head_name = "head"
    head = {}
    head["name"] = head_name
    head["inertial"] = {}
    head["inertial"][
        "origin"] = links_info["com"][head_name] - joints_origin["neck"]
    head["inertial"]["mass"] = links_info["mass"][head_name]
    head["inertial"]["inertia"] = {}
    head["inertial"]["inertia"]["ixx"] = links_info["inertia"][head_name][0]
    head["inertial"]["inertia"]["iyy"] = links_info["inertia"][head_name][1]
    head["inertial"]["inertia"]["izz"] = links_info["inertia"][head_name][2]
    head["inertial"]["inertia"]["ixy"] = links_info["inertia"][head_name][3]
    head["inertial"]["inertia"]["ixz"] = links_info["inertia"][head_name][4]
    head["inertial"]["inertia"]["iyz"] = links_info["inertia"][head_name][5]
    head["visual"] = {}
    head["visual"]["origin"] = np.array([0, 0, 0]) - joints_origin["neck"]
    head["visual"]["geometry"] = {}
    head["visual"]["geometry"]["type"] = "mesh"
    head["visual"]["geometry"]["filename"] = "meshes/" + head_name + ".stl"

    head["collision"] = {}
    head["collision"]["origin"] = np.array([0, 0, 0]) - joints_origin["neck"]
    head["collision"]["geometry"] = {}
    head["collision"]["geometry"]["type"] = "mesh"
    head["collision"]["geometry"]["filename"] = "meshes/" + head_name + ".stl"

    links.append(body)

    if not remove_head_tail:
        links.append(head)
        links.append(tail)
    return links


def create_urdf(links, joints, robot_name="my_robot"):
    robot = ET.Element("robot", name=robot_name)

    # Add links
    for link in links:
        link_elem = ET.SubElement(robot, "link", name=link["name"])
        # Inertial
        if "inertial" in link:
            inertial = ET.SubElement(link_elem, "inertial")
            origin = ET.SubElement(
                inertial,
                "origin",
                xyz="{} {} {}".format(*link["inertial"]["origin"]),
                rpy="0 0 0")
            mass = ET.SubElement(inertial,
                                 "mass",
                                 value=str(link["inertial"]["mass"]))
            inertia = ET.SubElement(inertial,
                                    "inertia",
                                    ixx=str(link["inertial"]["inertia"]["ixx"]),
                                    iyy=str(link["inertial"]["inertia"]["iyy"]),
                                    izz=str(link["inertial"]["inertia"]["izz"]),
                                    ixy=str(link["inertial"]["inertia"]["ixy"]),
                                    ixz=str(link["inertial"]["inertia"]["ixz"]),
                                    iyz=str(link["inertial"]["inertia"]["iyz"]))
        # Visual
        if "visual" in link:
            visual = ET.SubElement(link_elem, "visual")
            origin = ET.SubElement(
                visual,
                "origin",
                xyz="{} {} {}".format(*link["visual"]["origin"]),
                rpy="0 0 0")
            geometry = ET.SubElement(visual, "geometry")
            if link["visual"]["geometry"]["type"] == "box":
                size = " ".join(map(str, link["visual"]["geometry"]["size"]))
                ET.SubElement(geometry, "box", size=size)
            elif link["visual"]["geometry"]["type"] == "sphere":
                radius = str(link["visual"]["geometry"]["radius"])
                ET.SubElement(geometry, "sphere", radius=radius)
            elif link["visual"]["geometry"]["type"] == "mesh":
                filename = link["visual"]["geometry"]["filename"]
                scale = "0.001 0.001 0.001"
                ET.SubElement(geometry, "mesh", filename=filename, scale=scale)
        # Collision
        if "collision" in link:
            collision = ET.SubElement(link_elem, "collision")
            origin = ET.SubElement(
                collision,
                "origin",
                xyz="{} {} {}".format(*link["collision"]["origin"]),
                rpy="0 0 0")
            geometry = ET.SubElement(collision, "geometry")
            if link["collision"]["geometry"]["type"] == "box":
                size = " ".join(map(str, link["collision"]["geometry"]["size"]))
                ET.SubElement(geometry, "box", size=size)
            elif link["collision"]["geometry"]["type"] == "sphere":
                radius = str(link["collision"]["geometry"]["radius"])
                ET.SubElement(geometry, "sphere", radius=radius)
            elif link["collision"]["geometry"]["type"] == "mesh":
                filename = link["collision"]["geometry"]["filename"]
                scale = "0.001 0.001 0.001"
                ET.SubElement(geometry, "mesh", filename=filename, scale=scale)

    # Add joints
    for joint in joints:
        joint_elem = ET.SubElement(robot,
                                   "joint",
                                   name=joint["name"],
                                   type=joint["type"])
        ET.SubElement(joint_elem, "parent", link=joint["parent"])
        ET.SubElement(joint_elem, "child", link=joint["child"])
        ET.SubElement(joint_elem,
                      "origin",
                      xyz="{} {} {}".format(*joint["origin"]),
                      rpy="0 0 0")
        if "axis" in joint:
            ET.SubElement(joint_elem,
                          "axis",
                          xyz="{} {} {}".format(*joint["axis"]))
        if "limit" in joint:
            ET.SubElement(joint_elem,
                          "limit",
                          lower=str(joint["limit"]["lower"]),
                          upper=str(joint["limit"]["upper"]),
                          effort=str(joint["limit"]["effort"]),
                          velocity=str(joint["limit"]["velocity"]))

    return ET.ElementTree(robot)


def write_urdf(links, joints, filename, robot_name="my_robot"):
    tree = create_urdf(links, joints, robot_name)
    xml_str = ET.tostring(tree.getroot(), encoding="utf-8")
    parsed = xml.dom.minidom.parseString(xml_str)
    with open(filename, "w", encoding="utf-8") as f:
        f.write(parsed.toprettyxml(indent="  "))


def urdf_gen(args):
    robot_name = "mudkip"
    write_urdf(get_links(args.remove_head_tail, args.enable_toe),
               get_joints(args.remove_head_tail, args.enable_toe),
               f"{robot_name}.urdf", robot_name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='Mudkip URDF generator.')
    parser.add_argument('--remove_head_tail',
                        type=bool,
                        default=False,
                        help='Remove head and tail links and joints')
    parser.add_argument('--enable_toe',
                        type=bool,
                        default=False,
                        help='Add Toe links and joints')
    args = parser.parse_args()
    urdf_gen(args)
