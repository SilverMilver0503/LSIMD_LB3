function sysCall_init() 

    robot = sim.getObject('.')


    local obstacles = sim.createCollection(0)
    sim.addItemToCollection(obstacles, sim.handle_all, -1, 0)
    sim.addItemToCollection(obstacles, sim.handle_tree, robot, 1)


    usensors = {}
    for i = 1, 16, 1 do
        usensors[i] = sim.getObject("./ultrasonicSensor", {index = i-1})
        sim.setObjectInt32Param(usensors[i], sim.proxintparam_entity_to_detect, obstacles)
    end
    

    motorLeft = sim.getObject("./leftMotor")
    motorRight = sim.getObject("./rightMotor")


    noDetectionDist = 0.5
    maxDetectionDist = 0.2
    detect = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}


    braitenbergL = {-0.2,-0.4,-0.6,-0.8,-1,-1.2,-1.4,-1.6, 0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0}
    braitenbergR = {-1.6,-1.4,-1.2,-1,-0.8,-0.6,-0.4,-0.2, 0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0}
    

    v0      = 2.0  
    vSearch = 2.5   


    floorSensorHandles = {-1,-1,-1}
    floorSensorHandles[1] = sim.getObject("./LeftSensor")
    floorSensorHandles[2] = sim.getObject("./MiddleSensor")
    floorSensorHandles[3] = sim.getObject("./RightSensor")


    robotTrace = sim.addDrawingObject(
        sim.drawing_linestrip+sim.drawing_cyclic,
        2, 0, -1, 200,
        {1,1,0}, nil, nil, {1,1,0}
    )


    everSawLine    = false   
    noLineCounter  = 0       
    lastLineSide   = 0       
end


function sysCall_cleanup()
end 


function sysCall_sensing()
    sim.addDrawingObjectItem(robotTrace, sim.getObjectPosition(robot, sim.handle_world))
end


function sysCall_actuation() 

    for i = 1, 16, 1 do
        local res, dist = sim.readProximitySensor(usensors[i])
        if (res > 0) and (dist < noDetectionDist) then
            if (dist < maxDetectionDist) then
                dist = maxDetectionDist
            end
            detect[i] = 1 - ((dist - maxDetectionDist) / (noDetectionDist - maxDetectionDist))
        else
            detect[i] = 0
        end
    end
    

    local sensorReading = {false, false, false}
    for i = 1, 3, 1 do
        local result, data = sim.readVisionSensor(floorSensorHandles[i])
        if (result >= 0) then

            sensorReading[i] = (data[11] < 0.5)
        end
    end

    local sawLineNow = sensorReading[1] or sensorReading[2] or sensorReading[3]


    local lineError = 0
    if sensorReading[1] and not sensorReading[3] then
        lineError = -1
    elseif sensorReading[3] and not sensorReading[1] then
        lineError = 1
    elseif sensorReading[2] then
        lineError = 0
    end

    if sawLineNow then
        noLineCounter = 0

        if lineError ~= 0 then
            lastLineSide = lineError
        end
    else
        noLineCounter = noLineCounter + 1
    end

    local vLeft, vRight


    if sawLineNow and not everSawLine then
        vLeft  = 0
        vRight = 0
        everSawLine = true


    elseif sawLineNow then

        vLeft  = v0
        vRight = v0


        local Kp = 1.0
        local turn = Kp * lineError


        vLeft  = vLeft  + turn
        vRight = vRight - turn


        for i = 1, 16, 1 do
            vLeft  = vLeft  + braitenbergL[i] * detect[i] * 0.3
            vRight = vRight + braitenbergR[i] * detect[i] * 0.3
        end


    elseif everSawLine and noLineCounter < 30 then

        local fwd = 1.0 
        local w   = 0.8

        local dir = 1
        if lastLineSide < 0 then
            dir = -1  
        end

        vLeft  = fwd + w * dir
        vRight = fwd - w * dir

        for i = 1, 16, 1 do
            vLeft  = vLeft  + braitenbergL[i] * detect[i]
            vRight = vRight + braitenbergR[i] * detect[i]
        end


    else

        local dir = 1
        if lastLineSide < 0 then
            dir = -1
        end

        vLeft  =  vSearch * dir
        vRight = -vSearch * dir

        for i = 1, 16, 1 do
            vLeft  = vLeft  + braitenbergL[i] * detect[i]
            vRight = vRight + braitenbergR[i] * detect[i]
        end
    end

    sim.setJointTargetVelocity(motorLeft,  vLeft)
    sim.setJointTargetVelocity(motorRight, vRight)
end
