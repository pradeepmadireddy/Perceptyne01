import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import matplotlib.pyplot as plt
import numpy as np
import PIL.Image as Image
import io
import base64
import cv2
import imutils
import math

# import imageAcquisitionModulePRV2
# import imageProcModulePRV2 as IPM
# import IKModulePRV2 as IKM
import motionControlModulePRV2 as MCM
# import controLoopModule


#client = RemoteAPIClient(host='localhost', port=23005)
client = RemoteAPIClient()
#client.verbose = 3
sim = client.getObject('sim')
simIK = client.getObject('simIK')
simOMPL = client.getObject('simOMPL')


def sysCall_init():
    corout = coroutine.create(coroutineMain)

def sysCall_actuation():
    if coroutine.status(corout) != 'dead':
        ok, errorMsg = coroutine.resume(corout)
        if errorMsg:
            error(debug.traceback(corout, errorMsg), 2)

def getConfig():
    retVal = []
    for i in range(1, len(simJointHandles)+1):
        retVal.append(sim.getJointPosition(simJointHandles[i-1]))
    return retVal

def setConfig(config):
    for i in range(1, len(simJointHandles)+1):
        sim.setJointTargetPosition(simJointHandles[i-1], config[i-1])
        #client.step()

def configurationValidationCallback(config):
    tmp = getConfig()
    setConfig(config)
    res = sim.checkCollision(robotCollection, sim.handle_all)
    setConfig(tmp)
    print(res[0])
    return res[0] == 0


def moveToConfig(client, sim, rHjH, conf,maxVel,maxAccel,maxJerk):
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
    #print("This is moveJoint function", jtHandle)

    i = 0
    target = 3
##    if(jtHandle == sim.getObject("/wJ2")):
##        target = 200
##
    while (i<target):
        joint_position_status = sim.setJointTargetPosition(jtHandle, joint_angle)
        #time.sleep(0.5)
        #print(i)
        i=i+1
        client.step()
    return

                                ##main##


# Get a few handles
simBase = sim.getObject('/PR')
simJointHandles = []
useForProjection = []

for i in range(1, 8):
    simJointHandles.append(sim.getObject('/PR/j', {'index':i - 1}))
    useForProjection.append(1 if i <= 3 else 0)

print(simJointHandles)

simTip = sim.getObject('/PR/RH/tip')
# simTarget = sim.getObject('/Cup/TargetDummy')
targets = [sim.getObject('/target1'), sim.getObject('/target2'), sim.getObject('/target3'), sim.getObject('/target4')]
simTarget= targets[2]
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
while tcnt <=1 :
    # Find a collision-free config that matches a specific pose :
    pose = sim.getObjectPose(simTarget, simBase)
    simIK.setObjectPose(ikEnv, ikTarget, ikBase, pose)

    config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 3.65, 10, [.1, .1, .1, 3])
    pose2 = sim.getObjectPose(simTarget, simTip)

    tmp = getConfig()
    targetPos = config
    setConfig(targetPos) # Quick movement to target
    setConfig(tmp)       # And back to original Config

    tcnt = tcnt + 1

simTarget= targets[0]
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
while tcnt <=1 :
    # Find a collision-free config that matches a specific pose :
    pose = sim.getObjectPose(simTarget, simBase)
    simIK.setObjectPose(ikEnv, ikTarget, ikBase, pose)

    config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 3.65, 10, [.1, .1, .1, 3])

    pose2 = sim.getObjectPose(simTarget, simTip)

    tmp = getConfig()
    targetPos = config
    setConfig(targetPos) # Quick movement to target
    setConfig(tmp)       # And back to original Config
    tcnt = tcnt + 1

simTarget= targets[1]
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
while tcnt <=1 :
    # Find a collision-free config that matches a specific pose :
    pose = sim.getObjectPose(simTarget, simBase)
    simIK.setObjectPose(ikEnv, ikTarget, ikBase, pose)

    config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 3.65, 10, [.1, .1, .1, 3])

    pose2 = sim.getObjectPose(simTarget, simTip)

    tmp = getConfig()
    targetPos = config
    setConfig(targetPos) # Quick movement to target
    # setConfig(tmp)       # And back to original Config

    tcnt = tcnt + 1

simTarget= targets[2]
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
while tcnt <=1 :
    # Find a collision-free config that matches a specific pose :
    pose = sim.getObjectPose(simTarget, simBase)
    simIK.setObjectPose(ikEnv, ikTarget, ikBase, pose)

    config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 3.65, 10, [.1, .1, .1, 3])
    pose2 = sim.getObjectPose(simTarget, simTip)

    tmp = getConfig()
    targetPos = config
    setConfig(targetPos) # Quick movement to target
    setConfig(tmp)       # And back to original Config

    tcnt = tcnt + 1

yawAngle = 0
pitchAngle = 1.57
rollAngle = 0.78
alphaAngle,betaAngle,gammaAngle=sim.yawPitchRollToAlphaBetaGamma(yawAngle,pitchAngle,rollAngle)
print(alphaAngle, betaAngle, gammaAngle)