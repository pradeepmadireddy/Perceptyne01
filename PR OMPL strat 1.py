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

# def movCallback(config, vel, accel, handles):
#     print('inside movcallback; rcvd config is: \n', config)
#     for i in range(1,len(handles)+1):
#         if sim.isDynamicallyEnabled(handles[i-1]):
#             #print('inside movcallback; dynamically enabled \n')
#             sim.setJointTargetPosition(handles[i - 1], config[i - 1])
#             #client.step()
#             #print('inside movcallback; setjttgtpos result: \n', result)
#             # for j in range(0, 3, 1):
#             #     result = sim.setJointTargetPosition(handles[i-1], config[i-1])
#             #     client.step()
#             #     print('inside movcallback; setjttgtpos result: \n', result)
#         else:
#             sim.setJointPosition(handles[i-1], config[i-1])
#
# def moveToConfig(handles, maxVel, maxAccel, maxJerk, targetConf):
#     currentConf = []
#     for i in range(1,len(handles)+1):
#         currentConf.append(sim.getJointPosition(handles[i-1]))
#     print('movetoconfig: current config: \n', currentConf)
#     print('movetoconfig: target config: \n', targetConf)
#     sim.moveToConfig(-1, currentConf, None, None, maxVel, maxAccel, maxJerk, targetConf, None, movCallback, handles)
#


def configurationValidationCallback(config):
    tmp = getConfig()
    setConfig(config)
    res = sim.checkCollision(robotCollection, sim.handle_all)
    setConfig(tmp)
    print(res[0])
    return res[0] == 0

# def distCallback(conf1, conf2):
#     d = 0
#     for i in range(1, 8):
#         a = conf2[i-1] - conf1[i-1]
#         d += a*a
#     return math.sqrt(d)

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
#
# rsJ0 = sim.getObject("/PR/RSJ0")
# rsJ1 = sim.getObject("/PR/RSJ1")
# rsJ2 = sim.getObject("/PR/RSJ2")
# reJ0 = sim.getObject("/PR/REJ")
# rwJ0 = sim.getObject("/PR/RWJ0")
# rwJ1 = sim.getObject("/PR/RWJ1")
# rwJ2 = sim.getObject("/PR/RWJ2")
for i in range(1, 8):
    simJointHandles.append(sim.getObject('/PR/j', {'index':i - 1}))
    useForProjection.append(1 if i <= 3 else 0)

print(simJointHandles)
# for i in range(1, 8):
#
#     sim.setJointTargetPosition(simJointHandles[0], -11.570)
#     sim.setJointTargetPosition(simJointHandles[0], 0)
#     sim.setJointTargetPosition(simJointHandles[0], 11.570)
#
#     sim.setJointTargetPosition(simJointHandles[1], -3.14)
#     sim.setJointTargetPosition(simJointHandles[1], -1.570)
#     sim.setJointTargetPosition(simJointHandles[1], 0)
#
#     sim.setJointTargetPosition(simJointHandles[2], -1.570)
#     sim.setJointTargetPosition(simJointHandles[2], 0)
#     sim.setJointTargetPosition(simJointHandles[2], 1.570)
#
#     sim.setJointTargetPosition(simJointHandles[3], -1.570)
#     sim.setJointTargetPosition(simJointHandles[3], 0)
#     sim.setJointTargetPosition(simJointHandles[3], 1.570)
#
#     sim.setJointTargetPosition(simJointHandles[4], -1.570)
#     sim.setJointTargetPosition(simJointHandles[4], 0)
#     sim.setJointTargetPosition(simJointHandles[4], 1.570)
#
#     sim.setJointTargetPosition(simJointHandles[5], -1.570)
#     sim.setJointTargetPosition(simJointHandles[5], 0)
#     sim.setJointTargetPosition(simJointHandles[5], 1.570)
#
#     sim.setJointTargetPosition(simJointHandles[6], -1.370)
#     sim.setJointTargetPosition(simJointHandles[6], 0)
#     sim.setJointTargetPosition(simJointHandles[6], 0.170)
#
#
#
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
# Run a simulation in stepping mode:
#client.setStepping(True)

#sim.startSimulation()

w0 = 0
while (w0 < 2):
    print('Initializing Hand')
    # MD0_motion = sim.setJointTargetVelocity(MD1, -clv2)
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

print('Initializing Arm')
# Initialize Config for DH zero
targetPos = [0, -1.57, -1.57, 1.57, -1.57, 0, 0]
setConfig(targetPos)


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

# now loop over the 4 target poses :

tcnt = 1
while tcnt <=1 :
    # Find a collision-free config that matches a specific pose :
    pose = sim.getObjectPose(simTarget, simBase)
    simIK.setObjectPose(ikEnv, ikTarget, ikBase, pose)




    config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 0.1, 1.5, [1, 1, 1, 0.1])

    #temp = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 0.65, 1.65, [1, 1, 1, 0.1], configurationValidationCallback)
    # while True:
    #     config = simIK.findConfig(ikEnv, ikGroup, ikJointHandles, 3.65, 8.65, [0.1, 0.1, 0.1, 3])
    #     e = config[3]
    #     w = config[4]

        # if abs(w) < 0.01 :
        #     conf = config
        #     #config[3]
        #     break
    pose2 = sim.getObjectPose(simTarget, simTip)

    vel = 440  # 180    110
    accel = 480  # 40     40
    jerk = 180  # 80       80
    maxVel = [vel * math.pi / 180, vel * math.pi / 180, vel * math.pi / 180, vel * math.pi / 180, vel * math.pi / 180,vel * math.pi / 180, vel * math.pi / 180]
    maxAccel = [accel * math.pi / 180, accel * math.pi / 180, accel * math.pi / 180, accel * math.pi / 180,accel * math.pi / 180, accel * math.pi / 180, accel * math.pi / 180]
    maxJerk = [jerk * math.pi / 180, jerk * math.pi / 180, jerk * math.pi / 180, jerk * math.pi / 180,jerk * math.pi / 180, jerk * math.pi / 180, jerk * math.pi / 180]

    # tmp = getConfig()
    # print(tmp)
    # targetPos = config
    # #setConfig(config)
    # print('Moving to config')
    # moveToConfig(simJointHandles, maxVel, maxAccel, maxJerk, targetPos)
    # print(config)
    # moveToConfig(simJointHandles, maxVel, maxAccel, maxJerk, tmp)

    tmp = getConfig()
    targetPos = config
    #setConfig(targetPos) # Quick movement to target
    #setConfig(tmp)       # And back to original Config

    # targetPos = config
    # moveToConfig(simJointHandles, maxVel, maxAccel, maxJerk, targetPos)
    # #targetPos = tmp
    # moveToConfig(simJointHandles, maxVel, maxAccel, maxJerk, targetPos)

    if config:
        print('Found a Valid Config')
        noCollision = configurationValidationCallback(config)
        print(f'No Collision detected : {noCollision}')
        if noCollision :
    # found a collision-free config that matches the desired pose!
    # Now find a collision-free path (via path planning) that brings us from current config to the found config:
            task = simOMPL.createTask('task')
            simOMPL.setAlgorithm(task, simOMPL.Algorithm.PRMstar)
            states = 50        # no of points along the path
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