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
sim.startSimulation()

simIK = client.getObject('simIK')
simOMPL = client.getObject('simOMPL')

def getConfig():
    retVal = []
    for i in range(1, len(simJointHandles)+1):
        retVal.append(sim.getJointPosition(simJointHandles[i-1]))
    return retVal

def setConfig(config):
    for i in range(1, len(simJointHandles)+1):
        sim.setJointTargetPosition(simJointHandles[i-1], config[i-1])
        #client.step()

def setconfig(config):
    for i in range(1, len(simJointHandles)+1):
        sim.setJointPosition(simJointHandles[i-1], config[i-1])
        client.step()
def configurationValidationCallback(config):
    tmp = getConfig()
    setConfig(config)
    res = sim.checkCollision(robotCollection, sim.handle_all)
    setConfig(tmp)
    print(res[0])
    return res[0] == 0



def moveToConfig(client, sim, rHjH, path, conf,maxVel,maxAccel,maxJerk):
    i=0
    j=0
    print('path is: \n', path)
    for i in range(0, len(path), 7):
        print('joint target:\n', i)
        for j in range(0, 7, 1):
            #if (path[i+j] != prev_joint_angles[j]):
            #    print('Inside the actual if code')
            moveJoint(client, sim, rHjH[j], path[i+j])
            print('Joint Movement:\n',i+j)
            #prev_joint_angles[j] = path[i+j]

def moveJoint(client, sim, jtHandle, joint_angle):
    # print("This is moveJoint function", jtHandle)

    i = 0
    target = 3
    ##    if(jtHandle == sim.getObject("/wJ2")):
    ##        target = 200
    ##
    while (i < target):
        joint_position_status = sim.setJointTargetPosition(jtHandle, joint_angle)
        # time.sleep(0.5)
        # print(i)
        i = i + 1
        client.step()
    return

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

    transforms.append(sp.eye(4))  # Assuming the first joint is at the origin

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

    elif (joints[2] > pi / 3):

        joints[2] = pi / 3

    # Joint 4
    if (joints[3] < -pi / 3) :

        joints[3] = -pi / 3

    elif (joints[3] > pi / 3) :

        joints[3] = pi / 3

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
def i_kine(joints_init, target, DH_params, error_trace=False, no_rotation=True, joint_lims=True):
    joints = joints_init

    xr_desired = target[0:3, 0:3]
    xt_desired = target[0:3, 3]

    x_dot_prev = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    e_trace = []

    iters = 0

    print("Finding symbolic jacobian")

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

        joints += joint_change

        if (joint_lims): joints = joint_limits(joints)

        iters += 1

    print("Done in {} iterations".format(iters))

    print("Final position is:")
    print(final_xt)

    return (joints, e_trace) if error_trace else joints

    # This is just for visualizing the robot

def plot_pose(joints, DH_params):
    # Convert to list if it's an ndarray
    if (isinstance(joints, np.ndarray)):
        joints = joints.flatten().tolist()

    transforms = joint_transforms(DH_params)

    trans_EF = trans_EF_eval(joints, DH_params)

    pos_EF = trans_EF[0:3, 3]

    xs = []
    ys = []
    zs = []

    J = sp.zeros(6, DOF)

    for joint in range(DOF):

        trans_joint = transforms[0]

        for mat in transforms[1:joint + 1]:
            trans_joint = trans_joint * mat

        pos_joint = trans_joint[0:3, 3]

        pos_joint = pos_joint.subs(q1, joints[0])
        pos_joint = pos_joint.subs(q2, joints[1])
        pos_joint = pos_joint.subs(q3, joints[2])
        pos_joint = pos_joint.subs(q4, joints[3])
        pos_joint = pos_joint.subs(q5, joints[4])
        pos_joint = pos_joint.subs(q6, joints[5])

        xs.append(pos_joint[0])
        ys.append(pos_joint[1])
        zs.append(pos_joint[2])

    xs.append(pos_EF[0])
    ys.append(pos_EF[1])
    zs.append(pos_EF[2])

    fig = plt.figure(figsize=(8, 8))
    ax = fig.add_subplot(111, projection='3d')

    ax.set_xlim3d(-60, 60)
    ax.set_ylim3d(-60, 60)
    ax.set_zlim3d(0, 120)

    ax.set_xlabel('X axis')
    ax.set_ylabel('Y axis')
    ax.set_zlabel('Z axis')

    ax.plot(xs, ys, zs)



                                        ##main##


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
DH_params.append([0.35, q4, 0, -spi/2])
DH_params.append([0, q5, 0, spi/2])
DH_params.append([0, q6, 0, spi/2])
DH_params.append([0, 0, 0.12, spi/2])

print(DH_params)


# This is just for testing the robot plotting mechanism
#
# joints = [0, -pi/2, 0, pi/2, 0, 0]
#
# plot_pose(joints, DH_params)
# print(trans_EF_eval(joints, DH_params))


# Verify the two previous functions

# If you're trying to implement the jacobian, you can just take the symbolic jacobian that's printed and hard
# code that into your model

jacobian_symbolic = jacobian_expr(DH_params)

print(jacobian_symbolic)



joints = np.array([[0.0],[-pi/2],[0.0],[pi/2],[0.0],[0.0]])

target = np.array([[1, 0, 0, 40],
                   [0, -1, 0, 10],
                   [0, 0, -1, 30],
                   [0, 0, 0, 1]])

new_j, e_trace = i_kine(joints, target, DH_params, error_trace=True)

# plot_pose(new_j, DH_params)
#
# plt.figure(figsize=(8,8))
# plt.plot(e_trace)
# plt.title('Error Trace')


# Get a few handles
simBase = sim.getObject('/PR')
simJointHandles = []
useForProjection = []

for i in range(1, 8):
    simJointHandles.append(sim.getObject('/PR/j', {'index':i - 1}))
    useForProjection.append(1 if i <= 3 else 0)

print(simJointHandles)

rsJ0 = simJointHandles[0]
rsJ1 = simJointHandles[1]
rsJ2 = simJointHandles[2]
reJ0 = simJointHandles[3]
rwJ0 = simJointHandles[4]
rwJ1 = simJointHandles[5]
rwJ2 = simJointHandles[6]

#Hand movement
KN0 = sim.getObject("/RHLF0")
KN1 = sim.getObject("/RHLF1")
KN2 = sim.getObject("/RHLF2")
AN0 = sim.getObject("/RHRF0")
AN1 = sim.getObject("/RHRF1")
AN2 = sim.getObject("/RHRF2")
#MD0 = sim.getObject("/RHMF0")
MD1 = sim.getObject("/RHMF1")
MD2 = sim.getObject("/RHMF2")
TG0 = sim.getObject("/RHIF0")
TG1 = sim.getObject("/RHIF1")
TG2 = sim.getObject("/RHIF2")
AG0 = sim.getObject("/RHT0")
AG1 = sim.getObject("/RHT1")
AG2 = sim.getObject("/RHT2")
AG3 = sim.getObject("/RHT3")

clv1=1.5
clv2=-1.5
clv3=0

w0 = 0
while (w0 < 2):
    print('Initializing Hand')
    # MD0_motion = sim.setJointTargetVelocity(MD0, -clv2)
    MD1_motion = sim.setJointTargetVelocity(MD1, clv2)
    MD2_motion = sim.setJointTargetVelocity(MD2, clv2)
    #AN0_motion = sim.setJointTargetVelocity(AN0, clv2)
    AN1_motion = sim.setJointTargetVelocity(AN1, clv2)
    AN2_motion = sim.setJointTargetVelocity(AN2, clv2)
    #TG0_motion = sim.setJointTargetVelocity(TG0, clv2)
    TG1_motion = sim.setJointTargetVelocity(TG1, clv2)
    TG2_motion = sim.setJointTargetVelocity(TG2, clv2)
    #KN0_motion = sim.setJointTargetVelocity(KN0, clv2)
    KN1_motion = sim.setJointTargetVelocity(KN1, clv2)
    KN2_motion = sim.setJointTargetVelocity(KN2, clv2)
    #AG0_motion = sim.setJointTargetVelocity(AG0, clv2)
    AG1_motion = sim.setJointTargetVelocity(AG1, clv2)
    AG2_motion = sim.setJointTargetVelocity(AG2, clv2)
    AG3_motion = sim.setJointTargetVelocity(AG3, clv2)


    sim.setJointTargetVelocity(AN0, clv2)
    sim.setJointTargetVelocity(TG0, clv2)
    sim.setJointTargetVelocity(KN0, clv2)
    sim.setJointTargetVelocity(AG0, clv2)

    w0 = w0 + 1

clv1=1.5
clv2=-1.5
clv3=0

w0 = 0
while (w0 < 2):
    print('Initializing Arm')

    sim.setJointTargetVelocity(rsJ0, clv2)
    sim.setJointTargetVelocity(rsJ1, clv2)
    sim.setJointTargetVelocity(rsJ2, clv2)
    sim.setJointTargetVelocity(reJ0, clv1)
    sim.setJointTargetVelocity(rwJ0, clv2)
    sim.setJointTargetVelocity(rwJ1, clv2)
    sim.setJointTargetVelocity(rwJ2, clv2)


    w0 = w0 + 1

# Making Target Velocity Zero
# print('Target Velocity Zero')
#
# sim.setJointTargetVelocity(rsJ0, clv3)
# sim.setJointTargetVelocity(rsJ1, clv3)
# sim.setJointTargetVelocity(rsJ2, clv3)
# sim.setJointTargetVelocity(reJ0, clv3)
# sim.setJointTargetVelocity(rwJ0, clv3)
# sim.setJointTargetVelocity(rwJ1, clv3)
# sim.setJointTargetVelocity(rwJ2, clv3)

# Initialize Config for DH zero
targetPos = [0, -1.57, -1.57, 1.57, -1.57, 0, 0]
setconfig(targetPos)
tmp = getConfig()
print(tmp)

joints = np.array([tmp[0],tmp[1],tmp[2],tmp[3],tmp[4],tmp[5]])

# Define DH table

DH_params = []

DH_params.append([0,joints[0], 0, 1.57])
DH_params.append([0, joints[1], 0, -1.57])
DH_params.append([0.3, joints[2], 0, 1.57])
DH_params.append([0.35, joints[3], 0, -1.57])
DH_params.append([0, joints[4], 0, 1.57])
DH_params.append([0, joints[5], 0, 1.57])
DH_params.append([0, 0, 0.12, 1.57])

print("DH params are " , DH_params)


simTip = sim.getObject('/PR/RH/tip')
simTarget = sim.getObject('/Cup/TargetDummy')
targets = [sim.getObject('/target1'), sim.getObject('/target2'), sim.getObject('/target3'), sim.getObject('/target4')]

# Prepare robot collection:

robotCollection = sim.createCollection()
sim.addItemToCollection(robotCollection, sim.handle_tree, simBase, 0)

# Prepare an ik task(in order to be able to find configs that match specific end-effector poses) :

ikEnv = simIK.createEnvironment()
ikGroup = simIK.createGroup(ikEnv)
#ikElement, simToIkObjectMapping = simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget,simIK.constraint_pose)
#print(simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget, simIK.constraint_pose))
print(simBase, simTip, simTarget)
print(simIK.constraint_pose)
temp = simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget, simIK.constraint_pose)
#temp = simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget, simIK.constraint_pose)
print(temp[0])
print(temp[1])
print(temp[2])
ikElement = temp[0]
simToIkObjectMapping = temp[1]

# get a few handles from the IK world:

ikJointHandles = []
for handle in simJointHandles:
    ikJointHandles.append(simToIkObjectMapping[handle])

ikTarget = simToIkObjectMapping[simTarget]
ikBase = simToIkObjectMapping[simBase]


tcnt = 1
b = 0
while tcnt <=1 :
    # Find a collision-free config that matches a specific pose :
    pose = sim.getObjectPose(simTarget, simBase)
    simIK.setObjectPose(ikEnv, ikTarget, ikBase, pose)




    config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 0.1, 1.5, [1, 1, 1, 0.1])

    # while True:
    #     config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 3.65, 8.65, [0.1, 0.1, 0.1, 3])
    #     e = config[3]
    #     w = config[4]
    #
    #     if abs(w) < 0.01 :
    #         conf = config
    #         #config[3]
    #         break

    tmp = getConfig()
    targetPos = config
    # setConfig(targetPos) # Quick movement to target
    # setConfig(tmp)       # And back to original Config

    if config:
        print('Found a Valid Config')
        noCollision = configurationValidationCallback(config)
        print(f'No Collision detected : {noCollision}')
        if noCollision :
    # found a collision-free config that matches the desired pose!
    # Now find a collision-free path (via path planning) that brings us from current config to the found config:
            task = simOMPL.createTask('task')
            simOMPL.setAlgorithm(task, simOMPL.Algorithm.PRMstar)
            states = 5        # no of points along the path
            simOMPL.setStateSpaceForJoints(task, simJointHandles, useForProjection)
            simOMPL.setCollisionPairs(task, [robotCollection, sim.handle_all])
            simOMPL.setStartState(task, getConfig())
            simOMPL.setGoalState(task, config)
            # now we could add more goal states with simOMPL.addGoalState, to increase the chance to find a collision-free path. But we won't do it for simplicity's sake
            simOMPL.setup(task)
            print('ompl task is: \n', task)
            res, path = simOMPL.compute(task, 1, -1, states)
            #path = simOMPL.getPath(task)
            print('result of ompl is: \n ', res)
            print('ompl path is: \n', path)
            if res and path:
                n = len(path)
                #states = int(simOMPL.getPathStateCount(task, path))
                print(type(path), n)
                print(path)
                # We found a collision-free path
                # Now move along the path in a very simple way:
                #sw = sim.setThreadAutomaticSwitch(False)

                #MCM.executeMotion(client, sim, simJointHandles, path, maxVel, maxAccel, maxJerk)
                for i in range(1, states,1):

                    conf = simOMPL.getPathState(task, path, i)
                    print(conf)
                    print(f'Going to State {i} of path state count length : {states}')
                    setConfig(conf)   #Calling for movement to a configuration
                    #client.step()
                    # targetPos = conf
                    #
                    # moveToConfig(simJointHandles, maxVel, maxAccel, maxJerk, targetPos)
                    #print(f' target position {i}: {targetPos}')
                    #sim.switchThread()
                print('Target Configuration is',config)
                print('Configuration reached is',getConfig())
                #sim.setThreadAutomaticSwitch(sw)
            simOMPL.destroyTask(task)
            tcnt = tcnt + 1
    print('no config found')
    b = b+1
    if(b==5):
        break

