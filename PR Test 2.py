import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import matplotlib.pyplot as plt
import numpy as np
# import PIL.Image as Image
import io
import base64
import cv2
import imutils
import math

# import imageAcquisitionModulePRV2
# import imageProcModulePRV2 as IPM
# import IKModulePRV2 as IKM
# import motionControlModulePRV2 as MCM
# import controLoopModule


# client = RemoteAPIClient(host='localhost', port=23005)
client = RemoteAPIClient()
# client.verbose = 3
sim = client.getObject('sim')
simIK = client.getObject('simIK')
simOMPL = client.getObject('simOMPL')

# Get a few handles
simBase = sim.getObject('/PR')
lastJoint = sim.getObject('/PR/j/j/j/j/j/j')
simJointHandles = []
# useForProjection = []
#

for i in range(1, 7):
    simJointHandles.append(sim.getObject('/PR/j', {'index': i - 1}))
    # useForProjection.append(1 if i <= 3 else 0)

print(simJointHandles)

simTip = sim.getObject('/PR/Tip')
simTarget = sim.getObject('/TargetDummy')
simCuboid = sim.getObject('/PR/Cuboid')

# Prepare robot collection:

# robotCollection = sim.createCollection()
# sim.addItemToCollection(robotCollection, sim.handle_tree, simBase, 0)

# Prepare an ik task(in order to be able to find configs that match specific end-effector poses) :

ikEnv = simIK.createEnvironment()
ikGroup = simIK.createGroup(ikEnv)
print(simBase, simTip, simTarget)
print(simIK.constraint_pose)
temp = simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget, simIK.constraint_pose)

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

tcnt = 0
while tcnt < 20:
    print('Begin - loop iteration:\n', tcnt)

    # Compute targeted velocity vector and the targeted twist matrix
    target_posn = sim.getObjectPosition(simTarget, simBase)
    target_pose = sim.getObjectPose(simTarget, simBase)
    target_Matrix = sim.poseToMatrix(target_pose)
    targetMatrix = [target_Matrix[0:4],
                    target_Matrix[4:8],
                    target_Matrix[8:12],
                    [0,0,0,1]]
    print('target_posn: \n', target_posn)
    print('target_pose: \n', target_pose)
    print('target_pose_matrix: \n', targetMatrix)
    print('target_pose_matrix type: \n', targetMatrix)
    tip_posn = sim.getObjectPosition(simTip, simBase)
    tip_pose = sim.getObjectPose(simTip, simBase)
    tip_Matrix = sim.poseToMatrix(tip_pose)
    tipMatrix = [tip_Matrix[0:4],
                 tip_Matrix[4:8],
                 tip_Matrix[8:12],
                 [0,0,0,1]]
    print('tip_posn: \n', tip_posn)
    print('tip_pose: \n', tip_pose)
    print('tip_pose_matrix: \n', tipMatrix)
    time.sleep(2)

    disp_vector = [target_posn[0] - tip_posn[0], target_posn[1] - tip_posn[1], target_posn[2] - tip_posn[2]]
    print('disp_vector: \n', disp_vector)

    disp_mag = math.sqrt(
        (disp_vector[0] * disp_vector[0]) + (disp_vector[1] * disp_vector[1]) + (disp_vector[2] * disp_vector[2]))
    print('disp_mag: \n', disp_mag)

    vel_vector = [(disp_vector[0] / disp_mag), (disp_vector[1] / disp_mag), (disp_vector[2] / disp_mag)]
    print('vel_vector: \n', vel_vector)
    base_pos = sim.getObjectPosition(simBase, sim.handle_world)
    vel_vector = [vel_vector[0] + base_pos[0], vel_vector[1] + base_pos[1], vel_vector[2] + base_pos[2]]

    Thx = 0
    Thy = math.atan(vel_vector[2] / vel_vector[0])
    # Thz = math.atan(vel_vector[1]/(math.sqrt((vel_vector[0]*vel_vector[0]) + (vel_vector[2]*vel_vector[2]))))
    Thz = math.pi - math.atan(vel_vector[1] / (math.sqrt(
        (vel_vector[0] * vel_vector[0]) + (vel_vector[2] * vel_vector[2]))))  # Temporary correction as 180 minus theta
    print('Thy', Thy)
    print('Thz', Thz)
    R = [[math.cos(Thz) * math.cos(Thy), -math.sin(Thz), math.cos(Thz) * math.sin(Thy)],
         [math.sin(Thz) * math.cos(Thy), math.cos(Thz), math.sin(Thz) * math.sin(Thy)],
         [-math.sin(Thy), 0, math.cos(Thy)]]
    print('Rotation Matrix', R)
    Transform = [[R[0][0], R[0][1], R[0][2], tip_posn[0]],
                 [R[1][0], R[1][1], R[1][2], tip_posn[1]],
                 [R[2][0], R[2][1], R[2][2], tip_posn[2]],
                 [0, 0, 0, 1]]
    cub_pos = sim.getObjectPosition(simCuboid, simBase)
    cub_pos_matrix = [[cub_pos[0]],
                      [cub_pos[1]],
                      [cub_pos[2]],
                      [1]]
    cub_new_pos = np.matmul(Transform, cub_pos_matrix)
    print('Cube new pos:', cub_new_pos[0:3])
    sim.setObjectPosition(simCuboid, simBase, [cub_new_pos[0][0], cub_new_pos[1][0], cub_new_pos[2][0]])

    tip_twist = [[vel_vector[0]], [vel_vector[1]], [vel_vector[2]], [0], [0], [0]]
    scale = 10000
    tip_twist_slowed = [[vel_vector[0] / scale], [vel_vector[1] / scale], [vel_vector[2] / scale], [0], [0], [0]]
    print('tip_twist matrix is: \n', tip_twist)

    # config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 3.65, 10, [.1, .1, .1, 3])

    # Compute Inverse Jacobian
    print('result of compute Jacobian:', simIK.computeJacobian(ikEnv, ikGroup, 0))
    temp = simIK.computeJacobian(ikEnv,simBase,0,tip_pose,target_pose,[])
    print(temp)
    success = simIK.computeJacobian(ikEnv, ikGroup, 0)
    if success:
        jacobian, jacobiansize = simIK.getJacobian(ikEnv, ikGroup)
    print('size of Jacobian: \n', jacobiansize)
    print('Jacobian is: \n', jacobian)

    jacobian_matrix = []
    for i in range(0, jacobiansize[0], 1):
        temp = jacobian[i * jacobiansize[1]:(i + 1) * jacobiansize[1]]
        jacobian_matrix.append(temp)
    print('size of jacobian_matrix: \n', len(jacobian_matrix))
    print('jacobian_matrix is: \n', jacobian_matrix)
    inv_jacobian = np.linalg.inv(jacobian_matrix)
    print('size of inv_Jacobian: \n', len(inv_jacobian))
    print('inv_Jacobian is: \n', inv_jacobian)

    # get joint angle velocity matrix
    jt_angle_vel = np.matmul(inv_jacobian, tip_twist_slowed)
    print('size of jt_angle_vel: \n', jt_angle_vel.shape)
    print('jt_angle_vel to be set is: \n', jt_angle_vel)

    for i in range(0, len(simJointHandles), 1):
        sim.setJointTargetVelocity(simJointHandles[i], jt_angle_vel[i][0])
    client.step()

    for i in range(0, len(simJointHandles), 1):
        temp = sim.getJointTargetVelocity(simJointHandles[i])
        print(f'getJoint Velocity for joint{i} is{temp}: /n')
    # time.sleep(5)

    print('End - loop iteration:\n', tcnt)
    tcnt = tcnt + 1
for i in range(0, len(simJointHandles), 1):
    sim.setJointTargetVelocity(simJointHandles[i], 0)
    # print(f'Joint Velocity for joint{i} is{temp}: /n')
