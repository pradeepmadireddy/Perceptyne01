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


#client = RemoteAPIClient(host='localhost', port=23005)
client = RemoteAPIClient()
#client.verbose = 3
sim = client.getObject('sim')
simIK = client.getObject('simIK')
simOMPL = client.getObject('simOMPL')

simJointHandles = []
for i in range(1, 8):
    simJointHandles.append(sim.getObject('/PR/j', {'index':i - 1}))

rsJ0 = simJointHandles[0]       #sim.getObject("/RSJ0")
rsJ1 = simJointHandles[1]       #sim.getObject("/RSJ1")
rsJ2 = simJointHandles[2]       #sim.getObject("/RSJ2")
reJ0 = simJointHandles[3]       #sim.getObject("/REJ")
rwJ0 = simJointHandles[4]       #sim.getObject("/RWJ0")
rwJ1 = simJointHandles[5]       #sim.getObject("/RWJ1")
rwJ2 = simJointHandles[6]       #sim.getObject("/RWJ2")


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
clv2=-5
clv3=0
# Run a simulation in stepping mode:
client.setStepping(True)

sim.startSimulation()

w0 = 0
while (w0 < 30):
    print('Initializing Hand')
    # MD0_motion = sim.setJointTargetVelocity(MD1, -clv2)
    MD1_motion = sim.setJointTargetVelocity(MD1, clv2)
    MD2_motion = sim.setJointTargetVelocity(MD2, clv2)
    AN0_motion = sim.setJointTargetVelocity(AN0, clv2)
    AN1_motion = sim.setJointTargetVelocity(AN1, clv2)
    AN2_motion = sim.setJointTargetVelocity(AN2, clv2)
    TG0_motion = sim.setJointTargetVelocity(TG0, clv2)
    TG1_motion = sim.setJointTargetVelocity(TG1, clv2)
    TG2_motion = sim.setJointTargetVelocity(TG2, clv2)
    KN0_motion = sim.setJointTargetVelocity(KN0, clv2)
    KN1_motion = sim.setJointTargetVelocity(KN1, clv2)
    KN2_motion = sim.setJointTargetVelocity(KN2, clv2)
    AG0_motion = sim.setJointTargetVelocity(AG0, clv2)
    AG1_motion = sim.setJointTargetVelocity(AG1, clv2)
    AG2_motion = sim.setJointTargetVelocity(AG2, clv2)
    AG3_motion = sim.setJointTargetVelocity(AG3, clv2)
    print('Initializing Arm')
    EJ_motion = sim.setJointTargetPosition(reJ0, 0.2)
    WJ_motion = sim.setJointTargetPosition(rwJ0, 1.5)
    sim.setJointTargetPosition(rwJ1, -0.2)
    sim.setJointTargetPosition(rwJ2, 0.16)
    time.sleep(1)
    client.step()
    w0 = w0 + 1

# Visual Servo Control Loop
w1 = 0
w2 = 0
w3 = 0
w4 = 0

# Grasp Loop
# 1.Straighten Thumb
while (w2 < 30):
    print('Straighten Thumb')
    AG0_motion = sim.setJointTargetVelocity(AG0, -clv2)
    AG1_motion = sim.setJointTargetVelocity(AG1, -clv2)
    AG2_motion = sim.setJointTargetVelocity(AG2, clv2)
    AG3_motion = sim.setJointTargetVelocity(AG3, clv2)
    client.step()
    w2 = w2 + 1
# MCM.moveJoint(client, sim, sJ1, -0.1)
##MCM.moveJoint(client, sim, sJ0, -1.6)
##MCM.moveJoint(client, sim, sJ1, 0.2)
# MCM.moveJoint(client, sim, rwJ1, sim.getJointPosition(rwJ1)+(-10*math.pi/180))
#MCM.moveJoint(client, sim, rsJ1, sim.getJointPosition(rsJ1) + (7 * math.pi / 180))
#MCM.moveJoint(client, sim, rwJ2, sim.getJointPosition(rwJ2) + (-10 * math.pi / 180))
div = 3
while (w3 < 30 * div):
    print('Closing Hand')
    AG1_motion = sim.setJointTargetVelocity(AG1, 0.5 * clv2 / div)
    #AG0_motion = sim.setJointTargetVelocity(AG0, clv3 / div)
    client.step()
    w3 = w3 + 1
time.sleep(1)

while (w4 < 30 * div):
    print('Closing Hand')
    AG0_motion = sim.setJointTargetVelocity(AG0, -0.5*clv1 / div)
    #time.sleep(1)
    #AG1_motion = sim.setJointTargetVelocity(AG1, clv2 / div)
    AG2_motion = sim.setJointTargetVelocity(AG2, 0.5*clv1 / div)
    AG3_motion = sim.setJointTargetVelocity(AG3, 0.5*clv1 / div)
    MD1_motion = sim.setJointTargetVelocity(MD1, 2*clv1 / div)
    MD2_motion = sim.setJointTargetVelocity(MD2, 2*clv1 / div)
    AN1_motion = sim.setJointTargetVelocity(AN1, -2*clv2 / div)
    AN2_motion = sim.setJointTargetVelocity(AN2, -3*clv2 / div)

    TG1_motion = sim.setJointTargetVelocity(TG1, 2*clv1 / div)
    TG2_motion = sim.setJointTargetVelocity(TG2, 2*clv1 / div)
    KN1_motion = sim.setJointTargetVelocity(KN1, clv1 / div)
    KN2_motion = sim.setJointTargetVelocity(KN2, clv1 / div)

    client.step()
    w4 = w4 + 1
time.sleep(1)
# Reset joints to 0 vel
##while(w3 < 30):
##    print('Inside While3')
##    AG1_motion = sim.setJointTargetVelocity(AG1, clv3)
##    AG2_motion = sim.setJointTargetVelocity(AG2, clv3)
##    AG3_motion = sim.setJointTargetVelocity(AG3, clv3)
##
##    client.step()
##    w3 = w3 + 1
##MCM.moveJoint(client, sim, wJ2, -1.57)
# print('Lifting Up')
# MCM.moveJoint(client, sim, rsJ0, 0.8)

# MCM.moveJoint(client, sim, REJ, -2.5)

# sim.removeDrawingObject(sphereContainer)
sim.stopSimulation()
# sim.setInt32Param(sim.intparam_idle_fps, defaultIdleFps)
cv2.destroyAllWindows()