#Lua Code under

# function sysCall_init()
#     corout=coroutine.create(coroutineMain)
# end
#
# function sysCall_actuation()
#     if coroutine.status(corout)~='dead' then
#         local ok,errorMsg=coroutine.resume(corout)
#         if errorMsg then
#             error(debug.traceback(corout,errorMsg),2)
#         end
#     end
# end
#
# visualizePath=function(path)
#     if not _lineContainer then
#         _lineContainer=sim.addDrawingObject(sim.drawing_lines,3,0,-1,99999,{0.2,0.2,0.2})
#     end
#     sim.addDrawingObjectItem(_lineContainer,nil)
#     if path then
#         local pc=#path/3
#         for i=1,pc-1,1 do
#             lineDat={path[(i-1)*3+1],path[(i-1)*3+2],initPos[3],path[i*3+1],path[i*3+2],initPos[3]}
#             sim.addDrawingObjectItem(_lineContainer,lineDat)
#         end
#     end
# end
#
#
# function coroutineMain()
#     robotHandle=sim.getObject('.')
#     targetHandle=sim.getObject('/GoalConfiguration')
#     initPos=sim.getObjectPosition(robotHandle,sim.handle_world)
#     initOrient=sim.getObjectOrientation(robotHandle,sim.handle_world)
#     t=simOMPL.createTask('t')
#     ss={simOMPL.createStateSpace('2d',simOMPL.StateSpaceType.pose2d,robotHandle,{-0.5,-0.5},{0.5,0.5},1)}
#     simOMPL.setStateSpace(t,ss)
#     simOMPL.setAlgorithm(t,simOMPL.Algorithm.RRTConnect)
#     simOMPL.setCollisionPairs(t,{sim.getObject('./start'),sim.handle_all})
#     startpos=sim.getObjectPosition(robotHandle,sim.handle_world)
#     startorient=sim.getObjectOrientation(robotHandle,sim.handle_world)
#     startpose={startpos[1],startpos[2],startorient[3]}
#     simOMPL.setStartState(t,startpose)
#     goalpos=sim.getObjectPosition(targetHandle,sim.handle_world)
#     goalorient=sim.getObjectOrientation(targetHandle,sim.handle_world)
#     goalpose={goalpos[1],goalpos[2],goalorient[3]}
#     simOMPL.setGoalState(t,goalpose)
#     simOMPL.setup(t)
#     r,path=simOMPL.compute(t,4,-1,800)
#     if simOMPL.hasApproximateSolution(t) then
#         print('Did not find an exact solution!')
#     end
#     while path do
#         visualizePath(path)
#         -- Simply jump through the path points, no interpolation here:
#         for i=1,#path-3,3 do
#             pos={path[i],path[i+1],initPos[3]}
#             orient={initOrient[1],initOrient[2],path[i+2]}
#             sim.setObjectPosition(robotHandle,sim.handle_world,pos)
#             sim.setObjectOrientation(robotHandle,sim.handle_world,orient)
#             sim.switchThread()
#         end
#     end
# end