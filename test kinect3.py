import time
import numpy as np
import cv2
import os

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


filename ='kinect_rgb2.jpg'
depthfile = 'kinect_depth.jpg'

print('Program started')


client = RemoteAPIClient()
sim = client.getObject('sim')

# client.setStepping(True)
# sim.startSimulation()

kinect=sim.getObject('/kinect')
global pos
pos=sim.getObjectPosition(kinect,sim.handle_world)
print(f' kinect handle = {kinect}')
print(f' kinect position = {pos}')

visionSensorHandle = sim.getObject('/kinect/rgb')
depthSensorHandle = sim.getObject('/kinect/depth')

depthBuffer = sim.getVisionSensorDepth(depthSensorHandle)
print(depthBuffer)

#print(depthBuffer[1])
#print(f'depth buffer 0*1 is = {depthBuffer[0][1]}')
#print(depthCam)
#print(len(depthBuffer[0]))
#print(depthBuffer[0].shape)
depthBuffer = sim.unpackFloatTable(depthBuffer[0],0,307200,0)
print(len(depthBuffer))
print(depthBuffer)

# When simulation is not running, ZMQ message handling could be a bit
# slow, since the idle loop runs at 8 Hz by default. So let's make
# sure that the idle loop runs at full speed for this program:
defaultIdleFps = sim.getInt32Param(sim.intparam_idle_fps)
sim.setInt32Param(sim.intparam_idle_fps, 0)

# Run a simulation in stepping mode:


#while (t := sim.getSimulationTime()) < 3:
img, resX, resY = sim.getVisionSensorCharImage(visionSensorHandle)
img = np.frombuffer(img, dtype=np.uint8).reshape(resY, resX, 3)

# In CoppeliaSim images are left to right (x-axis), and bottom to top (y-axis)
# (consistent with the axes of vision sensors, pointing Z outwards, Y up)
# and color format is RGB triplets, whereas OpenCV uses BGR:
img = cv2.flip(cv2.cvtColor(img, cv2.COLOR_BGR2RGB), 0)

imgd, resX, resY = sim.getVisionSensorCharImage(depthSensorHandle)
#print(shape)
imgd = np.frombuffer(imgd, dtype=np.uint8).reshape(resY, resX, 3)

# In CoppeliaSim images are left to right (x-axis), and bottom to top (y-axis)
# (consistent with the axes of vision sensors, pointing Z outwards, Y up)
# and color format is RGB triplets, whereas OpenCV uses BGR:
imgd = cv2.flip(cv2.cvtColor(imgd, cv2.COLOR_BGR2RGB), 0)

# client.step()  # triggers next simulation step
cv2.imwrite(filename, img)
cv2.imwrite(depthfile, imgd)

image = imgd
cv2.imshow("depth_image",imgd)
cv2.waitKey()
gray =cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
cv2.imshow("gray_image",gray)

print(gray.shape)
print(np.amax(gray))
# file = open("file1.txt", "w+")
# content = str(gray)
# file.write(content)
# file.close()
ret,binary = cv2.threshold(gray,127,255,cv2.THRESH_BINARY)

contours,hierarchy = cv2.findContours(binary,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
print("Number of contours:" + str(len(contours)))

for cnt in contours:
    x,y,w,h = cv2.boundingRect(cnt)
    imgd1 = cv2.rectangle(imgd,(x,y),(x+w,y+h),(0,255,0),2)
    print(x,y,w,h)
    xd = x + w/2
    yd = y + h/2
    print(xd, yd)
    # print(imgd.shape)
    # print(imgd1.shape)
    print(f'Depth is {depthBuffer[int(xd) + (480-int(yd)) * 640]}')


#print(imgd)
cv2.imshow("image", imgd1)
cv2.waitKey()


sim.stopSimulation()

# Restore the original idle loop frequency:
sim.setInt32Param(sim.intparam_idle_fps, defaultIdleFps)

cv2.destroyAllWindows()

print('Program ended')
