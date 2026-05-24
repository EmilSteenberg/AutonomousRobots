%% Clear workspace, command window, and close all figures
clear all
clc
close all

%% Declare global variables for robot pose and laser scan data
global pose scan image centers

% Set the ROS domain ID for communication
setenv('ROS_DOMAIN_ID', '30');

% Display available ROS2 topics (for debug)
ros2 topic list

% Create a ROS2 node for communication
controlNode = ros2node('/base_station');

%% Define subscribers
odomSub = ros2subscriber(controlNode, '/odom', @odomCallback);                              % odometry topic
scanSub = ros2subscriber(controlNode, '/scan', @scanCallback, 'Reliability', 'besteffort'); % laser scan topic
imageSub = ros2subscriber(controlNode, '/camera/image_raw/compressed', @imageCallback);     % image topic

% Pause to allow ROS subscriptions to initialize
pause(1.0);

%% Main loop:
start = [3.545 36.17];                          % In m [x, y] from lower, left corner
goal = [23.65, 45.55];                          % In m [x, y] from lower, left corner
[prm, simplegrid_noninf_Rot] = V2_PRMtask();    % Func that returns the prm for planning and map for MCL
[path, mapFig] = getPath(prm, start, goal);     % Plan path from A to B
fixed_path = path;                              % Used to run everything in robot frame. Now obsolete

%% Map test for B to C
% start = [23.55, 53.95];   % In m [x, y] from lower, left corner
% goal = [20.5, 54.7];  
% [prm, simplegrid_noninf_Rot] = V2_PRMtask();
% [path, mapFig] = getPath(prm, start, goal);
% fixed_path = path;

%% MCL Initialisation
% Monte Carlo Localization setup
map = simplegrid_noninf_Rot;                        % Use map from V2_PRMtask()

rangeFinderModel = likelihoodFieldSensorModel;      % Create the rangeFinderModel object
rangeFinderModel.SensorLimits = [0.12 3.5];         % Our turtlebot scan ranges [min, max]
rangeFinderModel.Map = map;                         % Use set map
rangeFinderModel.SensorPose = [0 0 0];              % Assume LiDAR in the middle of the pose (prob. off by some cm)

rangeFinderModel.MeasurementNoise = 0.20;           % Tell model that readings might be impecise
rangeFinderModel.MaxLikelihoodDistance = 0.3;       % Tell our model what is a good match for between scan/wall
rangeFinderModel.ExpectedMeasurementWeight = 0.9;   % Tell that 90% of scans is expected to be map
rangeFinderModel.RandomMeasurementWeight = 0.1;     % Tell 10% should be random objects.

odomModel = odometryMotionModel;                    % Create the odometry model
odomModel.Noise = [0.10 0.10 0.15 0.15];            % Set the noise for the model / How much to trust odom

mcl = monteCarloLocalization;                       % Create MCL object
mcl.UseLidarScan = true;                            % Use lidar
mcl.MotionModel = odomModel;                        % Use odomModel
mcl.SensorModel = rangeFinderModel;                 % Use rangeFinderModel
mcl.UpdateThresholds = [0.02 0.02 0.02];            % When to update the MCL [x, y, theta]
mcl.ResamplingInterval = 1;                         % When to discard bad scans
mcl.ParticleLimits = [3000 10000];                  % Lower and upper limit for particles

mcl.InitialCovariance = diag([0.15 0.15 deg2rad(25)].^2);   % Initial covariance for starting point [x, y, theta]
mcl.InitialPose = [start(1) start(2) 0];                    % Initial [x, y, theta]

%% Debug Figure initialization
% Setup for the figure with all the important numbers
% such as pose, angular velocity, linear velocity 
screenSize = get(0, 'ScreenSize');
screenW = screenSize(3);
screenH = screenSize(4);

figClose = figure( ...
    "Name", "Robot debug - close this for stopping the robot", ...
    "NumberTitle", "off", ...
    "Position", [ ...
        20, ...
        0.30*screenH, ...
        0.30*screenW, ...
        0.55*screenH]);

debugText = uicontrol( ...
    figClose, ...
    "Style", "text", ...
    "Units", "normalized", ...
    "Position", [0.05 0.05 0.90 0.90], ...
    "HorizontalAlignment", "left", ...
    "FontName", "Consolas", ...
    "FontSize", 11, ...
    "String", "Waiting for data...");


%% Running the robot
%% Driving A to B
offset = 0;     % Originally made for if a general offset was measures, then it should be added to Odometry pose
                % Unused now.

% The if statement is now obsolete. Used to run purely on odometry data for
% the first few points due to bad MCL parameters. Now both if and else is
% the same
for p = 2:size(fixed_path, 1)   % First point is starting point, so excluding that.
    if p <= 4
        position_desired = fixed_path(p, :);    % Choose desired position
        [position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                                start, offset, true, false);    % Drive to desired position
    else
        position_desired = fixed_path(p, :);
        [position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                                start, offset, true, false);
    end
end
fprintf("Drove from A to B\n")


%% Searching for circles:
global foundBlue foundOrange    % Global variables because used across multiple scopes.
    
foundBlue = false;      % Blue hasn't been found
foundOrange = false;    % Orange hasn't been found

% We are centering the heading using our driveToPoint function, setting the
% goal point 15m down the hall from goal, which is 15m from where it stops
% in area B, and then not allowing it to use linearVelocity
fprintf("Centering heading\n") 
position_desired = [goal(1), goal(2)+15];   
[position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                        start, offset, true, true);


iteration = 0;                      % Used for moving down the hall

while ~foundBlue | ~foundOrange     % While both colors hasn't been found
    if iteration ~= 0               % No need to center again in first iteration
        fprintf("Centering heading\n")
        position_desired = [goal(1), goal(2)+15];
        [position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                                start, offset, true, true); 
    end
  
    fprintf("Looking for circle\n")
    foundInThisIter = findCircles(controlNode, figClose);   % Rotating slowly, looking for circles. 
                                                            % Updates foundBlue and foundOrange globally
    
    fprintf("Centering heading\n") 
    position_desired = [goal(1), goal(2)+15];
    [position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                            start, offset, true, true); 

    fprintf("Driving 1m to next search spot\n")
    position_desired = [goal(1), goal(2)+iteration+1.5];    % Driving 1m to next spot
    [position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                            start, offset, true, false);

    iteration = iteration + 1;                              % Count of amount of searches done. used for moving
end

%% Found blue and orange circle. Ready drive B to C

fprintf("Found all circles. Moving to B starting point\n")
start2 = [23.55, 53.95];    % In m [x, y] from lower, left corner.
% start2 is at the end of the hall, just before the doors

position_desired = [start2(1), start2(2)];
[position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                        start, offset, true, false);

goal2 = [20.5, 54.7];                           % Goal inside of area C.
[path, mapFig] = getPath(prm, start2, goal2);   % Calculate the path from B to C using prm made in the beginnning
fixed_path = path;                              % Obsolete

% Drive using new path.
for p = 1:size(fixed_path, 1)
    position_desired = fixed_path(p, :);
    [position, last_heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                            start, offset, false, false);
end

fprintf("Finally there!\n")


%% driveToPoint
function [position, heading] = driveToPoint(position_desired, controlNode, figClose, debugText, mapFig, mcl, ...
                                            start, offset, MCL_bool, centerHeading)
    % This function will be called in the main loop to drive the robot to the desired position
    % position_desired  : Position in world frame to drive to
    % controlNode       : Needed for the ros2publisher
    % figClose          : If this is close, abort function
    % debugText         : For printing values in figClose
    % mapFig            : For plotting odomPose and estimatedPose (mcl pose) 
    % mcl               : MCL object
    % start             : To offset the raw odometry pose from robot to world frame
    % offset            : Unused now, but to offset the odomPose if an offset was calculated
    % MCL_bool          : true = use only MCL, false = Use both odometry and MCL
    % centerHeading     : Sets linearVelocity = 0 so it just rotates towards position_desired
    
    global pose scan image  % Subsribed variables needed
    % Try starts here
    try
        %% Define publishers
        cmdPub = ros2publisher(controlNode, '/cmd_vel', 'geometry_msgs/Twist');
        
        %% Pre defined variables
        % Timings for object detection
        t0 = tic;
        t = 0;
        lastODTime = 0;
        ODInterval = 0.01;

        % Initial errors 
        et = 0;     % Angular error       
        ei_ang = 0; % Angular integraded error
        ei = 0;     % Linear integrated error

        % Anglefilter for object detection
        lim = 25;                                           % +- Limit for for forward and backward scans
        angleFMinFilter = wrapTo2Pi(deg2rad(-lim));         % Forward
        angleFMaxFilter = wrapTo2Pi(deg2rad(lim));          % Forward
        angleBMinFilter = wrapTo2Pi(deg2rad(180 - lim));    % Backward
        angleBMaxFilter = wrapTo2Pi(deg2rad(180 + lim));    % Backward
        
        % All angles collected from scan
        angles = scan.angle_min:scan.angle_increment:scan.angle_max;
        
        % Array/list for the kept angles and ranges of the scan
        filteredRanges = [];
        filteredAngles = [];
        
        % Plot the starting odomPose and estimatedPose
        figure(mapFig);
        hold on
        odomPosePlot = plot(NaN, NaN, 'bx', 'MarkerSize', 10, 'LineWidth', 2);
        estimatedPosePlot = plot(NaN, NaN, 'rx', 'MarkerSize', 10, 'LineWidth', 2);
        hold off
        
        % Counter for how many times MCL and ODOM updated the pose estimate
        MCL_counter = 0;
        ODOM_counter = 0;

        %% Create figure for TurtleBot's data    %% While loop for real-time visualization, until the figure is closed
        while true

            %% Current odometry heading
            quat = [pose.orientation.x pose.orientation.y pose.orientation.z pose.orientation.w];
            orientation = quat2eul(quat);
            headingOdom = orientation(3);
            
            % Current odometry pose, offset to world frame and with the offset added if it was calculated
            odomPoseRaw = [pose.position.x pose.position.y headingOdom];
            odomPose = [odomPoseRaw(1) + start(1) + offset, odomPoseRaw(2) + start(2), odomPoseRaw(3)];

            % Get the ranges and angles from the scan, and filter out invalid ranges (inf, NaN, too close, too far)
            rangesMCL = double(scan.ranges(:));
            anglesMCL = double(scan.angle_min:scan.angle_increment:scan.angle_max);
            anglesMCL = anglesMCL(1:length(rangesMCL));

            validMCL = isfinite(rangesMCL) & ...
                       rangesMCL >= 0.30 & ...
                       rangesMCL <= 3.5;

            scanData = lidarScan(rangesMCL(validMCL), anglesMCL(validMCL));
            
            covariance = NaN(3,3);                                              % Needded to avoid error
            [isUpdated, estimatedPose, covariance] = mcl(odomPose, scanData);   % Update MCL with odometry and scan data

            if ~MCL_bool        % If true, only use MCL pose. If false, use both, and update which one is used
                if isUpdated
                    % fprintf("MCL updated pose estimate.\n");
                    position = estimatedPose(1:2);
                    heading = estimatedPose(3);
                    MCL_counter = MCL_counter + 1;
                    
                else
                    % fprintf("ODOM updated pose estimate.\n");
                    position = odomPose(1:2);
                    heading = odomPose(3);
                    ODOM_counter = ODOM_counter + 1;
                end
            else                % If true
                position = estimatedPose(1:2);
                heading = estimatedPose(3);
            end

          
            % Update the map figure with the new odomPose and estimatedPose
            if isvalid(mapFig)
                set(odomPosePlot, ...
                    'XData', odomPose(1), ...
                    'YData', odomPose(2));

                set(estimatedPosePlot, ...
                    'XData', estimatedPose(1), ...
                    'YData', estimatedPose(2));

                drawnow limitrate
            end


            %% Update time
            old_t = t;
            t = toc(t0);

            %% Laser scan data for the object detection
            if (t - lastODTime) >= ODInterval
                ranges = scan.ranges;
                
                % make sure angles and ranges have the same length, just in case
                angles = angles(1:length(ranges));
                
                % Find valid indices inside -lim° til +lim°
                validIdx = angles >= angleFMinFilter | angles <= angleFMaxFilter | angles >= angleBMinFilter & angles <= angleBMaxFilter;
                
                % Fitler ranges and angles based on valid indices
                filteredRanges = ranges(validIdx);
                filteredAngles = angles(validIdx);
        
                % remove invalid ranges (inf, NaN, too close, too far)
                validRangeIdx = isfinite(filteredRanges);
                filteredRanges = filteredRanges(validRangeIdx);
                filteredAngles = filteredAngles(validRangeIdx);
                
                lastODTime = t;
            end

            %% Calculate errors
            ex = position_desired(1) - position(1);     % Error in x
            ey = position_desired(2) - position(2);     % Error in y
            heading_desired = atan2(ey, ex);            % Desired heading to the target point
            old_et = et;                                % Previous angular error, used for derivative term
            et = wrapToPi(heading_desired - heading);   % Angular error between current heading and desired heading, wrapped to [-pi, pi]
            ei_ang = ei_ang + et * (t - old_t);         % Update integral of angular error
            ei_ang = clip(ei_ang, -2, 2);               % Clip integral to prevent windup

            detdt = (et - old_et) / (t - old_t);        % Derivative of angular error

            distance = sqrt(ex^2 + ey^2);               % Distance to the target point
            ei = ei + distance * (t - old_t);           % Update integral of distance error

            if abs(et) > deg2rad(10) || distance > 1.5  % Term is obsolete, since we removed the angular integral
                ei_ang = 0;
            end
            ei_ang = 0;                                 % Removed the angular integral, since it was causing instability and works fine without

            %% Break if within 10cm
            if distance < 0.10
                fprintf("Stopping\n");
                cmdMsg = ros2message('geometry_msgs/Twist');
                cmdMsg.linear.x = 0;
                cmdMsg.angular.z = 0;
                send(cmdPub, cmdMsg);
                pause(1.0)
                ME = MException('NonExeption:EndProgram', 'The program was closed.');
                throw(ME)
            end

            %% Obstacle Avoidance
            % Calculate the repulsive force of each valid scan point
            Repulsive = filteredRanges;
            repulsiveX = 0;
            repulsiveY = 0;
            for i = 1:length(filteredRanges)
                di = filteredRanges(i);                                 % Distance to scan point
                theta = filteredAngles(i);                              % Angle of scan point relative to robot's heading

                Repulsive(i) = repulsive(di);                           % Using function which is lower down
            
                repulsiveX = repulsiveX + Repulsive(i) * cos(theta);    % Split into X and Y for linear and angular velocity
                repulsiveY = repulsiveY + Repulsive(i) * sin(theta);
            end

            % Turn off repulsive forces for debugging
            % repulsiveX = 0;   
            % repulsiveY = 0;


            %% PID
            % PID controller for heading/orientation
            if distance > 5     % Be more agressive when far away
                Kph = 0.2;
            else
                Kph = 0.1;
            end

            Kdh = 0.0;          % Differential term for heading turned off
            Kih = 0.01;         % Integral term for heading, turned on, but not really since we set ei_ang = 0
  
            integral_ang = Kih * ei_ang;    % Integral term for heading

            angularVelocity = double(et * Kph + Kdh * detdt + integral_ang - repulsiveY);   % PID for heading

            % Make sure the robot turns in the direction of the shortest angle
            if et > pi
                angularVelocity = -angularVelocity;
            end
            
            % PID controller for position
            Kpp = 1.0;
            % Kdp = 0.5;
            Kip = 0.1;
            integral = Kip * ei;
            integral = clip(integral, -1, 1);
            linearVelocity = double(distance * Kpp + integral - repulsiveX);    % PID for linear velocity
            
            % To avoid the clamp (We actually clamp linear velocity later anyway):
            vL = linearVelocity - 2*angularVelocity/0.16;
            vR = linearVelocity + 2*angularVelocity/0.16;
            
            if abs(vL) > 0.2 || abs(vR) > 0.2
                scale = max(abs(vL), abs(vR)) / 0.2;
                vL = vL / scale;
                vR = vR / scale;
            end
            
            linearVelocity = (vL + vR) / 2;
            angularVelocity = (vR - vL) / 0.16;
            
            % If the angle error is large, prioritize turning and slow down linear velocity
            if abs(et) > pi/16      
                linearVelocity = clip(linearVelocity, -0.02, 0.02);
            end

            % If centerHeading is true, set linear velocity to 0 to only rotate towards the target point.
            if centerHeading
                linearVelocity = 0;
                if abs(et) < deg2rad(5)     % If within 5 degrees, centered, leave function.
                    fprintf("Heading centered\n")
                    ME = MException('NonExeption:EndProgram', 'The program was closed.');
                    throw(ME)   
                end
            end

            % angularVelocity = 0;   % Used for debugging

            %% Update figClose for debugging
            if isvalid(figClose) && isvalid(debugText)

                covDiag = diag(covariance);

                debugString = sprintf([ ...
                    'Target position:   [%.2f, %.2f]\n' ...
                    'Current position:  [%.2f, %.2f]\n' ...
                    'Heading:           %.3f rad\n\n' ...
                    'Distance error:    %.3f m\n' ...
                    'Angle error et:    %.3f rad\n' ...
                    'Integral ei_ang:   %.3f\n\n' ...
                    'Linear velocity:   %.3f m/s\n' ...
                    'Angular velocity:  %.3f rad/s\n\n' ...
                    'Covariance:\n' ...
                    '  x:               %.6f\n' ...
                    '  y:               %.6f\n' ...
                    '  theta:           %.6f\n\n' ...
                    'ODOM counter:      %d\n' ...
                    'MCL counter:       %d\n' ...
                    'MCL updated:       %d\n'], ...
                    position_desired(1), position_desired(2), ...
                    position(1), position(2), ...
                    heading, ...
                    distance, ...
                    et, ...
                    ei_ang, ...
                    linearVelocity, ...
                    angularVelocity, ...
                    covDiag(1), covDiag(2), covDiag(3), ...
                    ODOM_counter, ...
                    MCL_counter, ...
                    double(isUpdated));

                set(debugText, 'String', debugString);
                drawnow limitrate
            end
            
            %% Publish velocity commands
            cmdMsg = ros2message('geometry_msgs/Twist');            % Create message

            % cmdMsg.linear.x = linearVelocity;                     % Set linear velocity from PID (Unused)
            cmdMsg.linear.x = clip(linearVelocity, -0.2, 0.2);      % Clip linear velocity to max 0.2 m/s for safety. 
                                                                    % Should already be handled by the vL/vR clipping, but just in case.

            cmdMsg.angular.z = angularVelocity;                     % Set angular velocity from PID
            % cmdMsg.angular.z = clip(angularVelocity, -1.0, 1.0);  % Clipping unused

            send(cmdPub, cmdMsg);                                   % Send the command to the robot
        
            % Pause to visualize and delete old plots
            pause(0.01)
        
            % Exit the loop if the figure is closed
            if size(findobj(figClose)) == 0
                ME = MException('NonExeption:EndProgram', 'The program was closed.');
                throw(ME)
            end
            
        end
    
    % If try fails or if catch is triggered (like if the figure is closed)
    catch ME    
        % Stop the robot
        cmdMsg = ros2message('geometry_msgs/Twist');
        cmdMsg.linear.x = 0;
        cmdMsg.angular.z = 0;
        send(cmdPub, cmdMsg);

        % Clean up ROS subscriptions
        clear odomSub scanSub imageSub

        % Show the error
        if ~strcmp(ME.identifier, 'NonExeption:EndProgram')
            rethrow(ME)
        end
    end 
end

%% Callback functions
function odomCallback(message)
    % Use global variable to store the robot's position and orientation
    global pose

    % Extract position and orientation data from the ROS message
    pose = message.pose.pose;
end

function scanCallback(message)
    % Use global variable to store laser scan data
    global scan

    % Save the laser scan message
    scan = message;
end

function imageCallback(message)
    % Use global variable to store laser scan data
    global image

    % save the image and rotate it 180 degrees to match up/down with real world
    image = rosReadImage(message);
    image = imrotate(image, 180);
end

%% Repulsive function
function fdi = repulsive(di)
    % di: Distance from the robot to a scan

    d0 = 0.40;                                      % If scan is within 0.40m
    beta = 1.0;                                     % Scaling factor for the repulsive force
    if di == 0                                      % Scans with di = 0, means further than max range
        fdi = 0;

    elseif di <= d0                                 % If the scan is within the influence distance, calculate the repulsive force   
        fdi = 2*beta./(di.^2) .* (1./di + 1/d0);

    else                                            % If the scan is outside the influence distance, there is no repulsive force
        fdi = 0;
    end
end

%% Get Path function
function [path, mapFig] = getPath(prm, start, goal)
    % prm: The probabilistic roadmap planner object
    % start: Starting point in world frame [x, y]
    % goal: Goal point in world frame [x, y]

    % Returns:
    % path: The path from start to goal as a list of points [x, y]
    % mapFig: The figure object for the map, with the path, start and goal plotted on it

    % Setup the figure position on computer, 
    % so it doesn't overlap with the debug figure 
    % and is big enough to see the path clearly
    screenSize = get(0, 'ScreenSize');
    screenW = screenSize(3);
    screenH = screenSize(4);

    mapFig = figure( ...
        "Name", "Map figure", ...
        "NumberTitle", "off", ...
        "Position", [ ...
            0.65*screenW, ...
            0.10*screenH, ...
            0.30*screenW, ...
            0.75*screenH]);

    % plot the map and the path 
    hold on
    prm.show() % show path
    path = prm.findpath(start, goal); % query planner for path
    prm.show() % show path
    plot(start(1), start(2), 'r*', 'MarkerSize', 2), text(start(1), start(2), 'START')
    plot(goal(1), goal(2), 'ro', 'MarkerSize', 2), text(goal(1), goal(2), 'GOAL')
    hold off
end

%% circleDetect
function [obj, calcDistance, centers, red_out] = circleDetect(obj)
    % This function detects circles in the image, draws them, and calculates the distance to them based on their radius.

    % obj: The TurtleBotVisualise object, used to display the image

    % Returns:
    % obj: The updated TurtleBotVisualise object with the circles drawn on the image
    % calcDistance: The calculated distance to the circle based on its radius
    % centers: The centers of the detected circles in pixels
    % red_out: The red channel of the image after masking. Used for finding color of the circles.

    global image centers foundBlue foundOrange  % Subsribed image and global variables for found colors

    % Update RGB from global image variable
    red = image(:, :, 1);
    green = image(:, :, 2);
    blue = image(:, :, 3);

    % Create a mask for the blue and orange colors based on tweaked thresholds 
    mask_blue = (red > 5) & (red < 100) & (green < 120) & (green > 5) & (blue > 150);
    mask_orange = (red > 150) & (red < 220) & (green > 100) & (green < 200) & (blue > 20) & (blue < 100);

    % Make everything white
    red(:) = 255;
    green(:) = 255;
    blue(:) = 255;
    
    % Every pixel matching the color masks, set to the color, but only if the color hasn't been found yet.
    if ~foundBlue
        red(mask_blue) = 0;
        green(mask_blue) = 0;
        blue(mask_blue) = 255;
    end

    if ~foundOrange
        red(mask_orange) = 238;
        green(mask_orange) = 194;
        blue(mask_orange) = 68;
    end

    % Update red_out for color detection later in findCircles()
    red_out = red;

    % Image processing to find circles
    RGB = cat(3, red, green, blue);

    Grey = rgb2gray(RGB);
    imgBW = Grey < 200;
    
    SE = strel(1);
    imdil = imdilate(imgBW, SE);
    closing = imerode(imdil, SE);

    % Find circles in the image using imfindcircles. 
    [centers, radii] = imfindcircles(closing, [25 500] , "ObjectPolarity", "bright");

    % If there is a circle, draw it on the RGB image. This is just for visualization
    if ~isempty(centers)
        for k = 1:length(radii)
            RGB = insertShape(RGB, "Circle", ...
                [centers(k, 1), centers(k, 2), radii(k)], ...
                "LineWidth", 3, ...
                "Color", "green");
        end
    end

    % Calculate the distance to the circle based on its radius. 
    % The formula is based on a previous weeks exercise 
    % where we measured the radius of the circle in pixels at a known distance, 
    % and then derived the formula from that.
    if ~isempty(centers)
        calcDistance = 636.346 * 10 / radii;
    else
        calcDistance = 0;
    end

    % Update the image in the TurtleBotVisualise object
    obj = updateImage(obj, RGB);
end

%% FindCircles
function foundInThisIter = findCircles(controlNode, figClose)
    % This function will rotate the robot slowly, while looking for circles using the circleDetect function.
    % If a circle is found, it will line up with the circle using a simple PID controller, 
    % and then drive towards it to 1m using another PID. 
    % To determine its color an area of the center of the circle is analyzed and compared.

    % controlNode: Needed for the ros2publisher
    % figClose: If this is close, abort function

    % Returns:
    % foundInThisIter: A boolean that is true if a circle was found

    global scan pose image foundBlue foundOrange % Global variables for subscribed data and found colors


    foundInThisIter = true;                 % Initially true to run while loop, but will be set to false if no circles are found
    try
        visualise = TurtleBotVisualise();   % Image visualization object

        rot_speed = 0.35;                   % Rotation speed in rad/s
        t1 = tic;                           % Timer for integral part of centering the circle
        t_o1 = 0;
        ei = 0;                             % Initial integral error for centering the circle

        cmdPub = ros2publisher(controlNode, '/cmd_vel', 'geometry_msgs/Twist'); % Publisher for velocity commands
        centers = uint8.empty;              % Initial empty array for centers, since non is found yet

        while (~foundBlue | ~foundOrange) & foundInThisIter     % While both colors hasn't been found and we found a circle in the last iteration
                                                                % If we found a circle in the last iteration, but not both colors, 
                                                                % we want to keep looking for circles for the rest of the rotation
            foundInThisIter = false;    
            t0 = tic;                   % Timer
            t_o0 = toc(t0);

            % Rotate and look for circles
            while (t_o0 < (2*pi/rot_speed)) & isempty(centers)      % Rotate for set time and don't if a circle is already 
                
                cmdMsg = ros2message('geometry_msgs/Twist');        % Create message
                cmdMsg.angular.z = -rot_speed;                      % Set angular velocity for rotation
                send(cmdPub, cmdMsg);                               % Send the command

                t_o0 = toc(t0);                                      % Uptimedate 

                [visualise, calcDistance, centers, red_out] = circleDetect(visualise);   % Look for circles in the image

                if ~isempty(centers)                                % If a circle is found
                    fprintf("Circle found\n")

                    cmdMsg = ros2message('geometry_msgs/Twist');    % Stop rotating
                    cmdMsg.linear.x = 0;
                    cmdMsg.angular.z = 0;
                    send(cmdPub, cmdMsg);

                    pause(1)                                        % Pause to visualize since, framerate is low.
                    break
                end
            end
            
            % Update times for centering PID
            old_t1 = t_o1;
            t_o1 = toc(t1);

            % Keep visualizing  
            [visualise, calcDistance, centers, red_out] = circleDetect(visualise);

            % PID controller for heading
            Kph = 0.08;
            Kih = 0.02;

            if ~isempty(centers)    % If a circle is found
                fprintf("Centering circle\n")

                % Calculate the angular velocity needed to center the circle
                et = wrapToPi(atan2(centers(1, 1) - 320, calcDistance));
                ei = ei + et * (t_o1 - old_t1);
                integral = clip(Kih * ei, -0.2, 0.2);
                angularVelocity = -double(et * Kph + integral);

                % Make sure the robot turns in the direction of the shortest angle
                if et > pi
                    angularVelocity = -angularVelocity;
                end
                angularVelocity = clip(angularVelocity, -0.05, 0.05);

                % Send the command to rotate and center the circle
                cmdMsg = ros2message('geometry_msgs/Twist');
                cmdMsg.angular.z = angularVelocity;
                send(cmdPub, cmdMsg);
                
                if (abs(centers(1, 1) - 320) < 5)   % If the circle is centered within 5 pixels, drive towards it to 1m
                    fprintf("Circle centered, driving to 1m\n")
                    
                    % Stop the robot rotation before driving forward
                    cmdMsg = ros2message('geometry_msgs/Twist');
                    cmdMsg.linear.x = 0;
                    cmdMsg.angular.z = 0;
                    send(cmdPub, cmdMsg);

                    while true
                        % Keep visualizing and updating the distance to the circle
                        [visualise, calcDistance, centers, red_out] = circleDetect(visualise);

                        % PID controller for position
                        Kpp = 1.0;
                        % Kip = 0.1;
                        % integral = Kip * ei;
                        % integral = clip(integral, 0, 1);

                        % Calculate the linear velocity needed
                        linearVelocity = double((calcDistance - 100) * Kpp);

                        % Send the command to drive towards/away from the circle to reach 1m distance
                        cmdMsg = ros2message('geometry_msgs/Twist');
                        cmdMsg.linear.x = linearVelocity;
                        cmdMsg.linear.x = clip(linearVelocity, -0.05, 0.05);
                        send(cmdPub, cmdMsg)

                        if abs(calcDistance - 100) < 5  % If we are within 5cm of the target distance, stop and analyze the color

                            % Stop the robot
                            cmdMsg = ros2message('geometry_msgs/Twist');
                            cmdMsg.linear.x = 0;
                            cmdMsg.angular.z = 0;
                            send(cmdPub, cmdMsg);
                            
                            pause(1)
                            
                            % Make a square area around the center of the circle, 
                            % and analyze the red channel values to determine the color of the circle.
                            % We are using the red channel after masking, so we know the precise values for the colors
                            x = centers(1, 1);
                            y = centers(1, 2);
                            Area = red_out(y-5:y+5, x-5:x+5);
                            
                            % If more than 5 pixels in the area have the blue value, it's a blue circle. 
                            if sum(Area(:) == 0) > 5
                                fprintf("Circle found, it's blue!\n");

                                foundBlue = true;                       % Update global variable
                                imwrite(image, sprintf("blue.png"));    % Save the image of the found blue circle
                                centers = uint8.empty;                  % Clear centers to avoid analyzing the same circle again
                                foundInThisIter = true;                 % Set this to true to keep looking for circles

                            
                            % If more than 5 pixels in the area have the orange value, it's an orange circle.
                            elseif sum(Area(:) == 238) > 5
                                fprintf("Circle found, it's orange!\n");

                                foundOrange = true;                     % Update global variable           
                                imwrite(image, sprintf("orange.png"));  % Save the image of the found orange circle
                                centers = uint8.empty;                  % Clear centers to avoid analyzing the same circle again
                                foundInThisIter = true;                 % Set this to true to keep looking for circles
                            
                            % If neither color is detected, print that the color is unknown
                            else
                                fprintf("Circle found, but color is unknown.\nS");
                                imwrite(image, sprintf("unknown.png")); % Save the image 
                                centers = uint8.empty;                  % Clear centers
                            end
                            
                            break
                        end
                    end
                end
                
                foundInThisIter = true;   % Set this to true, because a circle was found, but not centered yet.
            end
            
            % If the figure is closed during the loop, break and stop the robot
            if size(findobj(figClose)) == 0
                fprintf("Figure closed, stopping robot.\n");
                ME = MException('NonExeption:EndProgram', 'The program was closed.');
                throw(ME)
            end
        end

        clear visualise     % Supposed to clear the visualization object, but it doesn't seem to work for some reason

    % If try fails or if catch is triggered (like if the figure is closed)
    catch ME
        % Stop the robot
        cmdMsg = ros2message('geometry_msgs/Twist');
        cmdMsg.linear.x = 0;
        cmdMsg.angular.z = 0;
        send(cmdPub, cmdMsg);

        % Clean up ROS subscriptions
        clear odomSub scanSub imageSub

        % Show the error
        if ~strcmp(ME.identifier, 'NonExeption:EndProgram')
            rethrow(ME)
        end
    end 
end