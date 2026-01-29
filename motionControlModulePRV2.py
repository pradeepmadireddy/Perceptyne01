import time
def executeMotion(client, sim, rHjH, path,maxVel,maxAccel,maxJerk):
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
    target = 1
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
