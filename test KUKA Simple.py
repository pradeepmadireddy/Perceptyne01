import time
from coppeliasim_zmqremoteapi_client  import RemoteAPIClient
import matplotlib.pyplot as plt
import numpy as np
import PIL.Image as Image
import io
import base64
import cv2
import imutils
import math

client = RemoteAPIClient()
#client.verbose = 3
sim = client.getObject('sim')
simIK = client.getObject('simIK')
simOMPL = client.getObject('simOMPL')

def getConfig():
    retVal = []
    for i in range(1, len(simJointHandles)+1):
        retVal.append(sim.getJointPosition(simJointHandles[i-1]))
    return retVal

def setConfig(config):
    for i in range(1, len(simJointHandles)+1):
        sim.setJointPosition(simJointHandles[i-1], config[i-1])

def movCallback(config, vel, accel, handles):
    for i in range(1,len(handles)+1):
        if sim.isDynamicallyEnabled(handles[i-1]):
            sim.setJointTargetPosition(handles[i-1], config[i-1])
        else:
            sim.setJointPosition(handles[i-1], config[i-1])
def moveToConfig(handles, maxVel, maxAccel, maxJerk, targetConf):
    currentConf = []
    for i in range(1,len(handles)+1):
        currentConf.append(sim.getJointPosition(handles[i-1]))
    sim.moveToConfig(-1, currentConf, None, None, maxVel, maxAccel, maxJerk, targetConf, None, movCallback, handles)


def ValidationCb():
    tmp = getConfig()
    setConfig(config)
    res = sim.checkCollision(robotCollection, sim.handle_all)
    setConfig(tmp)
    print(res)
    return res[0] == 0

            ##### main ###
simBase = sim.getObject('/robot')
simTip = sim.getObject('/robot/tip')
simTarget = sim.getObject('/target4')
simFloor = sim.getObject('/Floor')
targets = [sim.getObject('/target1'), sim.getObject('/target2'), sim.getObject('/target3'), sim.getObject('/target4'), sim.getObject('/target')]
simReference = sim.getObject('/robot/tip/ReferenceFrame_shape')
obstacles = [sim.getObject('/obstacle1'), sim.getObject('/obstacle2'), sim.getObject('/obstacle3'), sim.getObject('/obstacle4')]
simLinks = [sim.getObject('/robot/link'),sim.getObject('/robot/link/j/link'),sim.getObject('/robot/link/j/link/j/link'),sim.getObject('/robot/link/j/link/j/link/j/link'),sim.getObject('/robot/link/j/link/j/link/j/link/j/link'),sim.getObject('/robot/link/j/link/j/link/j/link/j/link/j/link'),sim.getObject('/robot/link/j/link/j/link/j/link/j/link/j/link/j/link')]



robotCollection = sim.createCollection()
sim.addItemToCollection(robotCollection, sim.handle_tree, simBase, 0)

ikEnv = simIK.createEnvironment()
ikGroup = simIK.createGroup(ikEnv)
temp = simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget, simIK.constraint_pose)
ikElement = temp[0]
simToIkObjectMapping = temp[1]

simJointHandles = []
useForProjection = []

for i in range(1, 8):
    simJointHandles.append(sim.getObject('/robot/j', {'index':i - 1}))
    useForProjection.append(1 if i <= 3 else 0)

ikJointHandles = []
for handle in simJointHandles:
    ikJointHandles.append(simToIkObjectMapping[handle])

config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 0.65, 0.1, [1, 1, 1, 0.1])
            ##ValidationCb check##
# while True:
#     tmp = getConfig()
#     setConfig(config)
#     res = sim.checkCollision(robotCollection, sim.handle_all)
#     Collision = not(res[0] == 0)
#     print(res)
#     print(res[0])
#     print(Collision)
#     if Collision :
#         setConfig(tmp)
#         break

jointHandles = []
for i in range(1, 8):
    jointHandles.append(sim.getObject('/robot/j', {'index': i-1}))
print(jointHandles)
vel = 440 #180    110
accel = 480 #40     40
jerk = 180 #80       80
maxVel = [vel*math.pi/180, vel*math.pi/180, vel*math.pi/180, vel*math.pi/180, vel*math.pi/180, vel*math.pi/180, vel*math.pi/180]
maxAccel = [accel*math.pi/180, accel*math.pi/180, accel*math.pi/180, accel*math.pi/180, accel*math.pi/180, accel*math.pi/180, accel*math.pi/180]
maxJerk = [jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180]
targetPos = config
moveToConfig(jointHandles, maxVel, maxAccel, maxJerk, targetPos)
print(f' target position : {targetPos}')
startPos = [0,0,0,0,0,0,0]
moveToConfig(jointHandles, maxVel, maxAccel, maxJerk, startPos)