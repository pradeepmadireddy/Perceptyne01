import time
import numpy as np
import cv2
import os
import math
import imutils

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


filename ='kinect_rgb.jpg'
depthfile = 'kinect_depth.jpg'
marked_image = 'marked_image.jpg'

print('Program started')


client = RemoteAPIClient()
sim = client.getObject('sim')

# client.setStepping(True)
# sim.startSimulation()

#Kinect Parameters (see if these can be obtained from the object properties automatically)
camXAngleInDegrees=57
camXResolution=640
camYResolution=480
camXHalfAngle=camXAngleInDegrees*0.5*math.pi/180
camYHalfAngle=(camXAngleInDegrees*0.5*math.pi/180)*48/64
nearClippingPlane=0.2
depthAmplitude=3.3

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
imgd = np.frombuffer(imgd, dtype=np.uint8).reshape(resY, resX, 3)

# In CoppeliaSim images are left to right (x-axis), and bottom to top (y-axis)
# (consistent with the axes of vision sensors, pointing Z outwards, Y up)
# and color format is RGB triplets, whereas OpenCV uses BGR:
imgd = cv2.flip(cv2.cvtColor(imgd, cv2.COLOR_BGR2RGB), 0)

# client.step()  # triggers next simulation step
cv2.imwrite(filename, img)
cv2.imwrite(depthfile, imgd)

image = img
cv2.imshow("rgb_image",img)
cv2.waitKey()
gray =cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
cv2.imshow("gray_image",gray)

blurred = cv2.GaussianBlur(image, (11, 11), 0)
cv2.imshow("blurred_image",blurred)
cv2.waitKey()

# define the lower and upper boundaries of the "green"
# cup in the HSV color space
greenLower = (29, 86, 6)
greenUpper = (64, 255, 255)
hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
cv2.imshow("hsv_image",hsv)
cv2.waitKey()
# construct a mask for the color "green", then perform
# a series of dilations and erosions to remove any small
# blobs left in the mask
mask = cv2.inRange(hsv, greenLower, greenUpper)
mask = cv2.erode(mask, None, iterations=2)
mask = cv2.dilate(mask, None, iterations=2)

cv2.imshow("mask_image",mask)
cv2.waitKey()
# find contours in the mask and initialize the current
# (x, y) center of the cup
cnts = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
cnts = imutils.grab_contours(cnts)
center = None
# only proceed if at least one contour was found
if len(cnts) > 0:
    # find the largest contour in the mask, then use
    # it to compute the minimum enclosing circle and
    # centroid
    c = max(cnts, key=cv2.contourArea)
    ((x, y), radius) = cv2.minEnclosingCircle(c)
    M = cv2.moments(c)
    center = (int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"]))
    # only proceed if the radius meets a minimum size
    if radius > 10:
        # draw the circle and centroid on the image,
        # then update the list of  tracked points
        cv2.circle(img, (int(x), int(y)), int(radius),(0, 255, 255), 2)
        cv2.circle(img, center, 5, (0, 0, 255), -1)
        cv2.imshow("marked_image", img)
        cv2.waitKey()
        cv2.imwrite(marked_image, img)

        print(x, y)
        db = depthBuffer[int(x) + (480 - int(y)) * 640]
        d = db*depthAmplitude + nearClippingPlane
        print(f'Depth is {d}')   # distance to the outer tip -- need to add the distance to origin



# print(imgd.shape)
# print(np.amax(imgd))
# file = open("file1.txt", "w+")
# content = str(gray)
# file.write(content)
# file.close()
#ret,binary = cv2.threshold(gray,127,255,cv2.THRESH_BINARY)

# contours,hierarchy = cv2.findContours(binary,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
# print("Number of contours:" + str(len(contours)))

# for cnt in contours:
#     x,y,w,h = cv2.boundingRect(cnt)
#     imgd1 = cv2.rectangle(imgd,(x,y),(x+w,y+h),(0,255,0),2)
#     print(x,y,w,h)
#     xd = x + w/2
#     yd = y + h/2
#     print(xd, yd)
#     # print(imgd.shape)
#     # print(imgd1.shape)
#     print(f'Depth is {depthBuffer[int(xd) + (480-int(yd)) * 640]}')


#print(imgd)
# cv2.imshow("image", imgd)
# cv2.waitKey()


sim.stopSimulation()

# Restore the original idle loop frequency:
sim.setInt32Param(sim.intparam_idle_fps, defaultIdleFps)

cv2.destroyAllWindows()

print('Program ended')
