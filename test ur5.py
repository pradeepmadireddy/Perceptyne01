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
# import motionControlModulePRV2 as MCM
# import controLoopModule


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

def movCallback(config, vel, accel, handles):
    for i in range(len(handles)):
        if sim.isDynamicallyEnabled(handles[i]):
            sim.setJointTargetPosition(handles[i], config[i])
        else:
            sim.setJointPosition(handles[i], config[i])

def moveToConfig(handles, maxVel, maxAccel, maxJerk, targetConf):
    currentConf = []
    for i in range(len(handles)):
        currentConf.append(sim.getJointPosition(handles[i]))
    sim.moveToConfig(-1, currentConf, None, None, maxVel, maxAccel, maxJerk, targetConf, None, movCallback, handles)

def coroutineMain():
    jointHandles = []
    for i in range(1, 7):
        jointHandles.append(sim.getObject('/UR5/joint', {'index': i-1}))
    print(jointHandles)
    vel = 80 #180
    accel = 20 #40
    jerk = 180 #80
    maxVel = [vel*math.pi/180, vel*math.pi/180, vel*math.pi/180, vel*math.pi/180, vel*math.pi/180, vel*math.pi/180]
    maxAccel = [accel*math.pi/180, accel*math.pi/180, accel*math.pi/180, accel*math.pi/180, accel*math.pi/180, accel*math.pi/180]
    maxJerk = [jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180, jerk*math.pi/180]
    targetPos1 = [90 * math.pi / 180, 90 * math.pi / 180, -90 * math.pi / 180, 90 * math.pi / 180, 90 * math.pi / 180,
                  90 * math.pi / 180]
    moveToConfig(jointHandles, maxVel, maxAccel, maxJerk, targetPos1)
    print(f' target pos 1 : {targetPos1}')

    # targetPos2 = [-90 * math.pi / 180, 45 * math.pi / 180, 90 * math.pi / 180, 135 * math.pi / 180, 90 * math.pi / 180,
    #               90 * math.pi / 180]
    # moveToConfig(jointHandles, maxVel, maxAccel, maxJerk, targetPos2)
    # print(f' target pos 2 : {targetPos2}')

    # targetPos3 = [0, 0, 0, 0, 0, 0]
    # moveToConfig(jointHandles, maxVel, maxAccel, maxJerk, targetPos3)
    # print(f' target pos 3 : {targetPos3}')


if __name__ == '__main__':
    coroutineMain()
