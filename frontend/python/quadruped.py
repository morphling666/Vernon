# import pybullet as p
# import pybullet_data
# import time
# import numpy as np

# # 初始化物理引擎
# p.connect(p.GUI)
# p.setAdditionalSearchPath(pybullet_data.getDataPath())

# # ------------------------------
# # 1. 加载模型和配置仿真参数
# # ------------------------------
# # 加载地面
# p.setGravity(0, 0, -9.8)
# plane_id = p.loadURDF("plane.urdf")

# # 加载四足机器人（替换为你的URDF路径）
# # robot_urdf = "/Users/yuanxinyu/Vernon/Vernon/robotics/models/littledog/LittleDog.urdf"
# robot_urdf = "laikago/laikago.urdf"
# robot_start_pos = [0, 0, 0.2]
# robot_start_orientation = p.getQuaternionFromEuler([0, 0, 0])
# robot_id = p.loadURDF(robot_urdf, robot_start_pos, robot_start_orientation,  flags=p.URDF_USE_INERTIA_FROM_FILE, useFixedBase=False)

# # 配置仿真参数
# sim_step = 0.02  # 20ms
# p.setTimeStep(sim_step)
# p.setRealTimeSimulation(0)  # 禁用实时仿真，手动控制步进

# # ------------------------------
# # 预定义机器人参数（根据你的URDF调整）
# # ------------------------------
# # 定义腿部连杆索引（示例值，需要根据实际URDF修改）
# num_joints = p.getNumJoints(robot_id)
# # 初始化关节状态
# for joint_id in range(num_joints):
#     p.resetJointState(robot_id, joint_id, targetValue=0.0, targetVelocity=0.0)

# def auto_detect_leg_links(robot_id):
#     leg_links = {}

#     # 遍历所有关节（每个关节对应一个子连杆）
#     num_joints = p.getNumJoints(robot_id)
#     for joint_id in range(num_joints):
#         joint_info = p.getJointInfo(robot_id, joint_id)
#         joint_name = joint_info[1].decode("utf-8")    # 关节名称
#         link_name = joint_info[12].decode("utf-8")    # 子连杆名称
#         link_id = joint_info[0]                       # 子连杆的 Link ID
#         # 定义关键词列表（根据你的 URDF 调整）
#         leg_keywords = ["front_left_lower_leg", "front_right_lower_leg", "back_left_lower_leg", "back_right_lower_leg"]
#         # 检查连杆名称是否包含关键词
#         if link_name in leg_keywords:
#             leg_links[link_name] = link_id

#     return leg_links

# leg_links = auto_detect_leg_links(robot_id)
# print(f"leg_links={leg_links}")
# # ------------------------------
# # 工具函数：计算多体系统整体属性
# # ------------------------------
# def get_whole_body_properties(robot_id):
#     total_mass = 0.0
#     com = np.zeros(3)
#     inertia = np.zeros((3, 3))

#     # ------------------------------
#     # 第一步：计算整体质心
#     # ------------------------------
#     num_joints = p.getNumJoints(robot_id)
#     for link_id in range(-1, num_joints):  # -1为基座
#         dynamics_info = p.getDynamicsInfo(robot_id, link_id)
#         mass = dynamics_info[0]

#         if link_id == -1:
#             # 基座的全局位置
#             base_position, _ = p.getBasePositionAndOrientation(robot_id)
#             com += mass * np.array(base_position)
#         else:
#             # 连杆的全局质心位置
#             link_state = p.getLinkState(robot_id, link_id, computeLinkVelocity=0, computeForwardKinematics=1)
#             world_com = np.array(link_state[0])  # 连杆质心在全局坐标系中的位置
#             com += mass * world_com

#         total_mass += mass

#     # 计算整体质心
#     if total_mass > 0:
#         com /= total_mass

#     # ------------------------------
#     # 第二步：计算惯性矩阵
#     # ------------------------------
#     for link_id in range(-1, num_joints):  # -1为基座
#         dynamics_info = p.getDynamicsInfo(robot_id, link_id)
#         mass = dynamics_info[0]
#         ixx, iyy, izz = dynamics_info[2]  # 惯性矩阵对角线元素（局部坐标系）
#         link_inertia_local = np.diag([ixx, iyy, izz])  # 局部惯性矩阵

#         if link_id == -1:
#             # 基座的全局位置和旋转
#             base_position, base_orientation = p.getBasePositionAndOrientation(robot_id)
#             rotation_matrix = np.array(p.getMatrixFromQuaternion(base_orientation)).reshape(3, 3)
#             link_inertia_world = rotation_matrix @ link_inertia_local @ rotation_matrix.T

#             # 使用平行轴定理调整惯性矩阵
#             r = np.array(base_position) - com  # 基座质心相对于整体质心的位置
#         else:
#             # 连杆的全局位置和旋转
#             link_state = p.getLinkState(robot_id, link_id, computeLinkVelocity=0, computeForwardKinematics=1)
#             world_com = np.array(link_state[0])  # 连杆质心在全局坐标系中的位置
#             world_orientation = np.array(link_state[1])  # 连杆的全局旋转（四元数）
#             rotation_matrix = np.array(p.getMatrixFromQuaternion(world_orientation)).reshape(3, 3)
#             link_inertia_world = rotation_matrix @ link_inertia_local @ rotation_matrix.T

#             # 使用平行轴定理调整惯性矩阵
#             r = world_com - com  # 连杆质心相对于整体质心的位置

#         # 平行轴定理
#         r_cross = np.array([
#             [0, -r[2], r[1]],
#             [r[2], 0, -r[0]],
#             [-r[1], r[0], 0]
#         ])  # 反对称矩阵
#         link_inertia_world += mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))

#         # 累加惯性矩阵
#         inertia += link_inertia_world

#     return total_mass, com, inertia

# # ------------------------------
# # 主仿真循环
# # ------------------------------
# while True:
#     start_time = time.time()

#     # ------------------------------
#     # 2. 获取系统属性
#     # ------------------------------
#     total_mass, com, inertia = get_whole_body_properties(robot_id)
#     # print(f"mass={total_mass}, com={com}, inertia={inertia}")
#     # 获取关节数
#     num_joints = p.getNumJoints(robot_id)

#     # 获取关节状态
#     joint_positions = [p.getJointState(robot_id, joint_id)[0] for joint_id in range(num_joints)]
#     joint_velocities = [p.getJointState(robot_id, joint_id)[1] for joint_id in range(num_joints)]
#     joint_accelerations = [0.0] * num_joints

#     # 验证参数长度
#     assert len(joint_positions) == num_joints
#     assert len(joint_velocities) == num_joints
#     assert len(joint_accelerations) == num_joints

#     # 计算逆动力学
#     Cterm = p.calculateInverseDynamics(robot_id, joint_positions, joint_velocities, joint_accelerations)
#     print("关节力矩:", Cterm)

#     # ------------------------------
#     # 3. 获取腿部信息
#     # ------------------------------
#     leg_data = {}
#     for leg_name, link_id in leg_links.items():
#         # 碰撞检测
#         contact_points = p.getContactPoints(
#             bodyA=robot_id,
#             bodyB=plane_id,
#             linkIndexA=link_id,
#             linkIndexB=-1
#         )

#         # 碰撞信息
#         collision_data = []

#         if contact_points:
#             for point in contact_points:
#                 collision_position_world = np.array(point[5])  # 碰撞点在全局坐标系中的位置
#                 collision_normal = np.array(point[7])         # 碰撞点的法向
#                 collision_force = point[9] * collision_normal # 法向力

#                 # 获取连杆的全局位置和旋转
#                 link_state = p.getLinkState(robot_id, link_id, computeLinkVelocity=0, computeForwardKinematics=1)
#                 link_world_position = np.array(link_state[4])  # 连杆局部坐标系的原点在全局坐标系中的位置
#                 link_world_orientation = np.array(link_state[5])  # 连杆局部坐标系的旋转（四元数）

#                 # 获取关节的全局位置和旋转
#                 joint_world_position = np.array(link_state[2])  # 关节坐标系的原点在全局坐标系中的位置
#                 joint_world_orientation = np.array(link_state[3])  # 关节坐标系的旋转（四元数）

#                 # 将碰撞点从全局坐标系转换到连杆局部坐标系
#                 rotation_matrix_link = np.array(p.getMatrixFromQuaternion(link_world_orientation)).reshape(3, 3)
#                 collision_position_local_link = rotation_matrix_link.T @ (collision_position_world - link_world_position)

#                 # 将碰撞点从全局坐标系转换到关节坐标系
#                 rotation_matrix_joint = np.array(p.getMatrixFromQuaternion(joint_world_orientation)).reshape(3, 3)
#                 collision_position_local_joint = rotation_matrix_joint.T @ (collision_position_world - joint_world_position)

#                  # 计算碰撞点的雅可比矩阵
#                 jacobian = p.calculateJacobian(
#                     robot_id,
#                     link_id,
#                     localPosition=collision_position_local_joint.tolist(),  # 碰撞点在连杆局部坐标系中的位置
#                     objPositions=joint_positions,
#                     objVelocities=joint_velocities,
#                     objAccelerations=joint_accelerations
#                 )
#                 # print(f"link name={leg_name}")
#                 # print(f"jacobian={jacobian}")
#                 # 保存碰撞信息和雅可比矩阵
#                 collision_data.append({
#                     "position": collision_position_world,
#                     "normal": collision_normal,
#                     "force": collision_force,
#                     "jacobian": np.array(jacobian)
#                 })

#         leg_data[leg_name] = {
#             "collisions": collision_data,
#         }
#     # ------------------------------
#     # 4. 控制器设计接口
#     # ------------------------------
#     """
#     在此处设计你的控制逻辑，示例伪代码：
#     1. 根据COM计算平衡所需的足端力
#     2. 通过雅可比矩阵将足端力转换为关节力矩
#     3. 应用关节控制
#     """
#     desired_forces = {}  # 根据COM偏移计算需要的力
#     joint_torques = np.zeros(p.getNumJoints(robot_id))

#     # for leg_name, data in leg_data.items():
#     #     if data["collisions"]:
#     #         # 示例：简单阻抗控制
#     #         kp = 100.0  # 刚度系数
#     #         com_error = com - desired_com_position
#     #         force = kp * com_error

#     #         # 通过雅可比矩阵转换到关节空间
#     #         J = data["jacobian"][:3, :]  # 线性部分
#     #         torque = J.T @ force
#     #         joint_torques += torque

#     # 应用关节控制
#     for joint_id in range(p.getNumJoints(robot_id)):
#         p.setJointMotorControl2(
#             robot_id,
#             joint_id,
#             p.TORQUE_CONTROL,
#             force=joint_torques[joint_id]
#         )

#     # ------------------------------
#     # 步进仿真
#     # ------------------------------
#     p.stepSimulation()

#     # 控制循环频率
#     elapsed = time.time() - start_time
#     if elapsed < sim_step:
#         time.sleep(sim_step - elapsed)

# # 断开连接
# p.disconnect()

import pybullet as p
import pybullet_data
import time

# 初始化物理引擎
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

p.setPhysicsEngineParameter(enableFileCaching=0)
p.setPhysicsEngineParameter(deterministicOverlappingPairs=1)
# 加载地面和机器人
p.setGravity(0, 0, -9.8)
plane_id = p.loadURDF("plane.urdf")
robot_id = p.loadURDF("laikago/laikago.urdf", [0, 0, 0.5],
                      p.getQuaternionFromEuler([0, 0, 0]),
                      flags=p.URDF_USE_INERTIA_FROM_FILE)

# 初始化关节状态
num_joints = p.getNumJoints(robot_id)
for joint_id in range(num_joints):
    p.resetJointState(robot_id, joint_id, targetValue=0.0, targetVelocity=0.0)

# 获取基座和关节状态
base_position, base_orientation = p.getBasePositionAndOrientation(robot_id)
base_linear_velocity, base_angular_velocity = p.getBaseVelocity(robot_id)
base_orientation_euler = p.getEulerFromQuaternion(base_orientation)

joint_positions = [
    p.getJointState(robot_id, joint_id)[0] for joint_id in range(num_joints)
]
joint_velocities = [
    p.getJointState(robot_id, joint_id)[1] for joint_id in range(num_joints)
]
joint_accelerations = [0.0] * num_joints

# 构造完整状态向量
full_positions = list(base_position) + list(
    base_orientation_euler) + joint_positions
full_velocities = list(base_linear_velocity) + list(
    base_angular_velocity) + joint_velocities
full_accelerations = [0.0] * len(full_positions)

# 调试输入
print(f"Full Positions: {full_positions}")
print(f"Full Velocities: {full_velocities}")
print(f"Full Accelerations: {full_accelerations}")

# 调用逆动力学
try:
    Cterm = p.calculateInverseDynamics(robot_id, joint_positions,
                                       joint_velocities, joint_accelerations)
    print("逆动力学计算成功！")
    print("关节力矩:", Cterm)
except Exception as e:
    print("逆动力学计算失败，错误信息:", e)
