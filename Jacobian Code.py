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

simBase = sim.getObject('/PR')
simJointHandles = []
useForProjection = []

for i in range(1, 8):
    simJointHandles.append(sim.getObject('/PR/j', {'index':i - 1}))
    useForProjection.append(1 if i <= 3 else 0)

print(simJointHandles)

simTip = sim.getObject('/PR/RH/tip')
simTarget = sim.getObject('/Cup/TargetDummy')

ikEnv = simIK.createEnvironment()
ikGroup = simIK.createGroup(ikEnv)

temp = simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget, simIK.constraint_pose)
#temp = simIK.addElementFromScene(ikEnv, ikGroup, simBase, simTip, simTarget, simIK.constraint_pose)
print(temp[0])
print(temp[1])
print(temp[2])
ikElement = temp[0]
simToIkObjectMapping = temp[1]

# --Using the older IK functionality:
# --jacobian,jacobianSize=sim.getIkGroupMatrix(ikGroupHandle,0)
# temp2 = sim.getIkGroupMatrix(ikGroup,0)
# --Using the new IK functionality:
#temp = simIK.getJacobian(ikEnv,ikGroup)
#jacobian,jacobianSize = simIK.getJacobian(ikEnv,ikGroup)

# 	list jacobian,list errorVector=simIK.computeJacobian(int environmentHandle,int baseObject,int lastJoint,int constraints,list tipMatrix,list targetMatrix=None,list constrBaseMatrix=None)
#temp2 = simIK.computeJacobian(ikEnv, simBase, simTip, simTarget)

temp2 = simIK.computeGroupJacobian(ikEnv,ikGroup)
print(temp2)
jacobian = temp2[0]
errorVector = temp2[1]
print(jacobian)
print(errorVector)

# -- jacobianSize[0] represents the row count of the Jacobian
# -- (i.e. the number of equations or the number of joints involved
# -- in the IK resolution of the given kinematic chain)
# -- Joints appear from tip to base.
#
# -- jacobianSize[1] represents the column count of the Jacobian
# -- (i.e. the number of constraints, e.g. x,y,z,alpha,beta,gamma,jointDependency,etc.)
#
# -- The Jacobian data is ordered row-wise, i.e.:
# -- [row1,col1],[row2,col1],..,[rowN,col1],[row1,col2],[row2,col2],etc.


                    # Lua Script #
# for i=1,jacobianSize[1],1 do
#     str=''
#     for j=1,jacobianSize[2],1 do
#         if #str~=0 then
#             str=str..', '
#         end
#         str=str..string.format("%.1e",jacobian[(j-1)*jacobianSize[1]+i])
#     end
#     print(str)
# end

# for i in range(1, jacobianSize[0], 1):
#     str_ = ''
#     for j in range(1, jacobianSize[1], 1):
#         if len(str_) != 0:
#             str_ = str_ + ', '
#         str_ = str_ + "{:.1e}".format(jacobian[(j-1)*jacobianSize[0]+i])
#     print(str_)