def visualizePath(path):
    global lineContainer
    global initPos
    sim.addDrawingObjectItem(lineContainer,None)
    if path is not None:
        pc=len(path)//3
        for i in range(len(path)//3):
            lineDat=[path[3*i+0],path[3*i+1],initPos[2]]
            sim.addDrawingObjectItem(lineContainer,lineDat)

def sysCall_thread():
    global lineContainer
    global initPos
    lineContainer=sim.addDrawingObject(sim.drawing_linestrip,3,0,-1,0,[0.2,0.2,0.2])
    robotHandle = sim.getObject('.')
    targetHandle = sim.getObject('/GoalConfiguration')
    initPos = sim.getObjectPosition(robotHandle,sim.handle_world)
    initOrient = sim.getObjectOrientation(robotHandle,sim.handle_world)
    t = simOMPL.createTask('t')
    ss =[simOMPL.createStateSpace('2d',simOMPL.StateSpaceType.pose2d,robotHandle,[-0.5,-0.5],[0.5,0.5],1)]
    simOMPL.setStateSpace(t,ss)
    simOMPL.setAlgorithm(t,simOMPL.Algorithm.RRTConnect)
    simOMPL.setCollisionPairs(t,[sim.getObject('./start'),sim.handle_all])
    startpos = sim.getObjectPosition(robotHandle,sim.handle_world)
    startorient = sim.getObjectOrientation(robotHandle,sim.handle_world)
    startpose = [startpos[0],startpos[1],startorient[2]]
    simOMPL.setStartState(t,startpose)
    goalpos = sim.getObjectPosition(targetHandle,sim.handle_world)
    goalorient = sim.getObjectOrientation(targetHandle,sim.handle_world)
    goalpose = [goalpos[0],goalpos[1],goalorient[2]]
    simOMPL.setGoalState(t,goalpose)
    simOMPL.setup(t)
    r,path = simOMPL.compute(t,4,-1,800)
    if path != None:
        visualizePath(path)
        # Simply jump through the path points, no interpolation here:
        for i in range(len(path)//3-1):
            pos = [path[3*i+0],path[3*i+1],initPos[2]]
            orient = [initOrient[0],initOrient[1],path[3*i+2]]
            sim.setObjectPosition(robotHandle,sim.handle_world,pos)
            sim.setObjectOrientation(robotHandle,sim.handle_world,orient)
            sim.switchThread()
