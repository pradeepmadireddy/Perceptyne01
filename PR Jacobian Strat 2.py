import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np
from numpy import cos, sin, pi
import sympy as sp
import time
import io
import base64
import cv2
import imutils
import math


client = RemoteAPIClient()
#client.verbose = 3
sim = client.getObject('sim')
client.setStepping(True)
defaultIdleFps = sim.getInt32Param(sim.intparam_idle_fps)
sim.setInt32Param(sim.intparam_idle_fps, 0)
simIK = client.getObject('simIK')
simOMPL = client.getObject('simOMPL')


# Using the combined DH transformation matrix
def DH_trans_matrix(params):
    d, theta, a, alpha = (params[0], params[1], params[2], params[3])

    mat = sp.Matrix(
        [[sp.cos(theta), -1 * sp.sin(theta) * sp.cos(alpha), sp.sin(theta) * sp.sin(alpha), a * sp.cos(theta)],
         [sp.sin(theta), sp.cos(theta) * sp.cos(alpha), -1 * sp.cos(theta) * sp.sin(alpha), a * sp.sin(theta)],
         [0, sp.sin(alpha), sp.cos(alpha), d],
         [0, 0, 0, 1]])

    return mat

# Get the transformations from the origin to each of the joints and the end effector
def joint_transforms(DH_params):
    transforms = []

    #transforms.append(sp.eye(4))  # Assuming the first joint is at the origin

    mat0 = sp.Matrix(
        [[0, 0, 1, 0.501],
         [0, -1, 0, 0.75],
         [1, 0, 0, 1.27],
         [0, 0, 0, 1]])
    transforms.append(mat0)  # First Transformation from World Origin to Shoulder Origin

    for el in DH_params:
        transforms.append(DH_trans_matrix(el))

    return transforms


# To get the jacobian we can use the cross product method since we have all the transformations

# Get the total transformation to the end effector
# This function gives the symbolic expression for the jacobian
def jacobian_expr(DH_params):

    transforms = joint_transforms(DH_params)

    trans_EF = transforms[0]

    for mat in transforms[1:]:
        trans_EF = trans_EF * mat

    pos_EF = trans_EF[0:3, 3]

    J = sp.zeros(6, DOF)

    for joint in range(DOF):

        trans_joint = transforms[0]

        for mat in transforms[1:joint + 1]:
            trans_joint = trans_joint * mat

        z_axis = trans_joint[0:3, 2]

        pos_joint = trans_joint[0:3, 3]

        Jv = z_axis.cross(pos_EF - pos_joint)

        Jw = z_axis

        J[0:3, joint] = Jv
        J[3:6, joint] = Jw

    # print('Before Simplification',J)
    # J = sp.simplify(J)
    return J

# This function evaluates a symbolic jacobian expression using provided joint angles
def jacobian_subs(joints, jacobian_sym):
    # Convert to list if it's an ndarray
    if (isinstance(joints, np.ndarray)):
        joints = joints.flatten().tolist()

    J_l = jacobian_sym

    J_l = J_l.subs(q1, joints[0])
    J_l = J_l.subs(q2, joints[1])
    J_l = J_l.subs(q3, joints[2])
    J_l = J_l.subs(q4, joints[3])
    J_l = J_l.subs(q5, joints[4])
    J_l = J_l.subs(q6, joints[5])

    return J_l

def trans_EF_eval(joints, DH_params):
    # Convert to list if it's an ndarray
    if (isinstance(joints, np.ndarray)):
        joints = joints.flatten().tolist()

    transforms = joint_transforms(DH_params)

    trans_EF = transforms[0]

    for mat in transforms[1:]:
        trans_EF = trans_EF * mat

    trans_EF_cur = trans_EF

    trans_EF_cur = trans_EF_cur.subs(q1, joints[0])
    trans_EF_cur = trans_EF_cur.subs(q2, joints[1])
    trans_EF_cur = trans_EF_cur.subs(q3, joints[2])
    trans_EF_cur = trans_EF_cur.subs(q4, joints[3])
    trans_EF_cur = trans_EF_cur.subs(q5, joints[4])
    trans_EF_cur = trans_EF_cur.subs(q6, joints[5])

    return trans_EF_cur

# This takes the current joints and saturates them to the joint limits if they're out of bounds

def joint_limits(joints):
    # Joint 1
    if (joints[0] < -pi / 3):

        joints[0] = -pi / 3

    elif (joints[0] > pi / 3):

        joints[0] = pi / 3

    # Joint 2
    if (joints[1] < -pi / 3):

        joints[1] = -pi /3

    elif (joints[1] > pi / 3):

        joints[1] = pi / 3

    # Joint 3
    if (joints[2] < -pi / 3):

        joints[2] = -pi / 3

    elif (joints[2] > pi / 2):

        joints[2] = pi / 2

    # Joint 4
    if (joints[3] < -2*pi / 3) :

        joints[3] = -2*pi / 3

    elif (joints[3] > 0) :

        joints[3] = 0

    return joints

    # Joint 5
    if (joints[4] < -pi / 3) :

        joints[4] = -pi / 3

    elif (joints[4] > pi / 3) :

        joints[4] = pi / 3

    # Joint 6
    if (joints[5] < -pi / 3):

        joints[5] = -pi / 3

    elif (joints[5] > pi / 3):

        joints[5] = pi / 3

    return joints


# joints_init is the current joint values for the robot
# target is the desired transformation matrix at the end effector
# set no_rotation to true if you only care about end effector position, not rotation
# set joint_lims to false if you want to allow the robot to ignore joint limits
# This is currently super slow since it's using all symbolic math
def i_kine(joints_init, target, DH_params, error_trace=True, no_rotation=True, joint_lims=True):
    joints = joints_init

    xr_desired = target[0:3, 0:3]
    xt_desired = target[0:3, 3]

    x_dot_prev = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    e_trace = []

    iters = 0

    # print("Finding symbolic jacobian")

    # We only do this once since it's computationally heavy
    # jacobian_symbolic = jacobian_expr(DH_params)

    print("Starting IK loop")

    final_xt = 0

    while (1):

        jac = jacobian_subs(joints, jacobian_symbolic)

        jac = np.array(jac).astype(np.float64)

        trans_EF_cur = trans_EF_eval(joints, DH_params)

        trans_EF_cur = np.array(trans_EF_cur).astype(np.float64)

        xr_cur = trans_EF_cur[0:3, 0:3]
        xt_cur = trans_EF_cur[0:3, 3]

        final_xt = xt_cur

        xt_dot = xt_desired - xt_cur

        # Find error rotation matrix
        R = xr_desired @ xr_cur.T

        # convert to desired angular velocity
        v = np.arccos((R[0, 0] + R[1, 1] + R[2, 2] - 1) / 2)
        r = (0.5 * sin(v)) * np.array([[R[2, 1] - R[1, 2]],
                                       [R[0, 2] - R[2, 0]],
                                       [R[1, 0] - R[0, 1]]])

        # The large constant just tells us how much to prioritize rotation
        xr_dot = 200 * r * sin(v)

        # use this if you only care about end effector position and not rotation
        if (no_rotation):
            xr_dot = 0 * r

        xt_dot = xt_dot.reshape((3, 1))

        x_dot = np.vstack((xt_dot, xr_dot))

        x_dot_norm = np.linalg.norm(x_dot)

        # print(x_dot_norm)

        if (x_dot_norm > 25):
            x_dot /= (x_dot_norm / 25)

        x_dot_change = np.linalg.norm(x_dot - x_dot_prev)

        # This loop now exits if the change in the desired movement stops changing
        # This is useful for moving close to unreachable points
        if (x_dot_change < 0.005):
            break

        x_dot_prev = x_dot

        e_trace.append(x_dot_norm)

        Lambda = 12
        Alpha = 1

        joint_change = Alpha * np.linalg.inv(jac.T @ jac + Lambda ** 2 * np.eye(DOF)) @ jac.T @ x_dot

        joint_changeT = joint_change.T
        joint_change = joint_changeT[0]
        print(joints)
        print(joint_change)
        print(e_trace)
        print(x_dot_change)

        joints += joint_change

        if (joint_lims): joints = joint_limits(joints)

        iters += 1






    print("Done in {} iterations".format(iters))

    print("Final position is:")
    print(final_xt)

    return (joints, e_trace) if error_trace else joints

def getConfig():
    retVal = []
    for i in range(1, len(simJointHandles) + 1):
        retVal.append(sim.getJointPosition(simJointHandles[i - 1]))
    return retVal

def setConfig(config, postol):
    for i in range(1, len(simJointHandles) + 1):
        # print("Initial Joint position of joint", i - 1, sim.getJointPosition(simJointHandles[i - 1]))
        # print("Target Position of joint:", i - 1, config[i - 1])
        while(1):
            sim.setJointTargetPosition(simJointHandles[i - 1], config[i - 1])
            client.step()
            # print("Current Joint Position of joint:", i - 1, sim.getJointPosition(simJointHandles[i - 1]))
            if (abs(sim.getJointPosition(simJointHandles[i - 1]) - config[i - 1]) < postol):
                break
        #client.step()

def setVelConfig(velConfig, veltol):
    for i in range(1, len(simJointHandles) + 1):
        print("Initial Joint velocity of joint", i-1, sim.getJointVelocity(simJointHandles[i - 1]))
        print("Target velocity of joint:", i-1, velConfig[i-1])
        while(1):
            sim.setJointTargetVelocity(simJointHandles[i - 1], velConfig[i-1])
            print("Current Joint velocity of joint:", i - 1, sim.getJointVelocity(simJointHandles[i - 1]))
            if(abs(sim.getJointVelocity(simJointHandles[i - 1])-velConfig[i-1]) < veltol):
                break
def setmode(mode):
    for i in range(1, 8):
        set = sim.setObjectInt32Param(simJointHandles[i - 1], sim.jointintparam_dynctrlmode, mode)

def setVelConfignT(velConfig):
    for i in range(1, len(simJointHandles) + 1):
        sim.setJointTargetVelocity(simJointHandles[i - 1], velConfig[i - 1])

                                       ##main##

sim.startSimulation()
# list of DH parameters
# Structure is d, theta, a, alpha in each row

# The theta angles are also referred to as qi

# Tells the code how many joint values to expect
DOF = 6

q1, q2, q3, q4, q5, q6 = sp.symbols('q1 q2 q3 q4 q5 q6')

# Value of pi from the symbolic library for convenience
spi = sp.pi

# Define DH table

DH_params = []

DH_params.append([0, q1, 0, spi/2])
DH_params.append([0, q2, 0, -spi/2])
DH_params.append([0.3, q3, 0, spi/2])
DH_params.append([0.31, q4, 0, -spi/2])
DH_params.append([0, q5, 0, spi/2])
DH_params.append([0, q6, 0, spi/2])
DH_params.append([0, 0, 0.12, 0])

print(DH_params)

print("Finding symbolic jacobian")
jacobian_symbolic = jacobian_expr(DH_params)

print('Jacobian',jacobian_symbolic)

joints = np.array([[0.0],[0.0],[pi/2],[pi/2],[0.0],[0.0]])

# Get a few handles
simBase = sim.getObject('/PR')
simJointHandles = []

for i in range(1, 8):
    simJointHandles.append(sim.getObject('/PR/j', {'index':i - 1}))
    # useForProjection.append(1 if i <= 3 else 0)
print('Joint Handles',simJointHandles)

# simGraph = [0,0,0,0]
# # useForProjection = []
# simGraph[0] = sim.getObject('/GraphsJ0')
# simGraph[1] = sim.getObject('/GraphsJ1')
# simGraph[2] = sim.getObject('/GraphsJ2')
# simGraph[3] = sim.getObject('/GraphEJ')
#
# print(simGraph)
# sJ0 = sim.addGraphStream(simGraph[0], 'sJ0 Joint Velocities', 'deg/s', 0, [1, 0, 0], 0)
# sJ1 = sim.addGraphStream(simGraph[1], 'sJ1 Joint Velocities', 'deg/s', 0, [0, 1, 0], 0)
# sJ2 = sim.addGraphStream(simGraph[2], 'sJ2 Joint Velocities', 'deg/s', 0, [0, 0, 1], 0)
# eJ = sim.addGraphStream(simGraph[3], 'Elbow Joint Velocities', 'deg/s', 0, [1, 0, 1], 0)
# sim.setGraphStreamValue(simGraph[0], sJ0, 180 * sim.getJointVelocity(simJointHandles[0]) / math.pi)
# sim.setGraphStreamValue(simGraph[1], sJ1, 180 * sim.getJointVelocity(simJointHandles[1]) / math.pi)
# sim.setGraphStreamValue(simGraph[2], sJ2, 180 * sim.getJointVelocity(simJointHandles[2]) / math.pi)
# sim.setGraphStreamValue(simGraph[3], eJ, 180 * sim.getJointVelocity(simJointHandles[3]) / math.pi)

# Graphs:
graph3dSpace = sim.getObject('/3dSpace')
graphJointSpace = sim.getObject('/jointSpace')



# Initialize Config for DH zero
velConfig = [0, 0, 0, 0, 0, 0, 0]
setVelConfignT(velConfig)
# for i in range(1, 8):
#     velSet = sim.setJointTargetVelocity(simJointHandles[i-1], 0)
#     print(velSet)
setmode(sim.jointdynctrl_position)
targetPos = [0, .2, 1.57, -2, 0, 0, 0]
setConfig(targetPos, 0.05)


setmode(sim.jointdynctrl_velocity)
velConfig = [0, 0, 0, 0, 0, 0, 0]
tol = .152
setVelConfig(velConfig, tol)
setmode(sim.jointdynctrl_position)

# set = sim.setObjectInt32Param(20,sim.jointintparam_dynctrlmode,sim.jointdynctrl_position)
# print(set)
# # set = sim.setObjectInt32Param(20,sim.jointintparam_dynctrlmode,sim.jointdynctrl_velocity)
# print(set)

tmp = getConfig()
print(tmp)
joints = np.array([tmp[0],tmp[1],tmp[2],tmp[3],tmp[4],tmp[5]])
print(joints)

simTip = sim.getObject('/PR/RH/tip')
simTarget = sim.getObject('/Cup/TargetDummy')
targets = [sim.getObject('/target1'), sim.getObject('/target2'), sim.getObject('/target3'), sim.getObject('/target4')]

print(simTarget)

# position = sim.getObjectPosition(simTarget, simBase)
# print(position)
# eulerAngles = sim.getObjectOrientation(simTarget, simBase)
# print(eulerAngles)
# matrix = sim.buildMatrix( position, eulerAngles)
# print(matrix)

position = sim.getObjectPosition(simTarget, sim.handle_world)
print(position)
eulerAngles = sim.getObjectOrientation(simTarget, sim.handle_world)
print(eulerAngles)
matrix = sim.buildMatrix( position, eulerAngles)
print(matrix)
target = np.array([[matrix[0],matrix[1],matrix[2],matrix[3]],
                    [matrix[4],matrix[5],matrix[6],matrix[7]],
                    [matrix[8],matrix[9],matrix[10],matrix[11]],
                    [0,0,0,1]])
print(target)



#sim.destroyGraphCurve(graph3dSpace,-1)

endEffectorVelX = sim.addGraphStream(graph3dSpace,'end effector velocity x','m/s',0,[1,0,0])
endEffectorVelY = sim.addGraphStream(graph3dSpace,'end effector velocity y','m/s',0,[0,1,0])
endEffectorVelZ = sim.addGraphStream(graph3dSpace,'end effector velocity z','m/s',0,[0,0.5,1])
jointVels = [0,0,0,0,0,0]
#sim.destroyGraphCurve(graphJointSpace,-1)
jointVels[0] = sim.addGraphStream(graphJointSpace,'joint 1 velocity','deg/s',0,[1,0,0])
jointVels[1] = sim.addGraphStream(graphJointSpace,'joint 2 velocity','deg/s',0,[0,1,0])
jointVels[2] = sim.addGraphStream(graphJointSpace,'joint 3 velocity','deg/s',0,[0,0.5,1])
jointVels[3] = sim.addGraphStream(graphJointSpace,'joint 4 velocity','deg/s',0,[1,1,0])
jointVels[4] = sim.addGraphStream(graphJointSpace,'joint 5 velocity','deg/s',0,[1,0,1])
jointVels[5] = sim.addGraphStream(graphJointSpace,'joint 6 velocity','deg/s',0,[0,1,1])


while(1):
    i_kine(joints, target, DH_params, error_trace=False, no_rotation=True, joint_lims=True)

    vel = sim.getObjectVelocity(simTip)
    print(vel)
    linVel = vel[0]
    sim.setGraphStreamValue(graph3dSpace,endEffectorVelX,linVel[0])
    sim.setGraphStreamValue(graph3dSpace,endEffectorVelY,linVel[1])
    sim.setGraphStreamValue(graph3dSpace,endEffectorVelZ,linVel[2])
    for i in range(1, 7):
        sim.setGraphStreamValue(graphJointSpace,jointVels[i-1],180*sim.getJointVelocity(simJointHandles[i-1])/math.pi)


sim.stopSimulation()
