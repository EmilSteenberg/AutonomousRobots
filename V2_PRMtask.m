%% Examples of PRM methods
% clear all
% clc
% close all

function [prm, simplegrid_noninf_Rot] = V2_PRMtask()
    % Making map
    map_width = 61.18;          % in meters
    map_height = 29.02;         % in meters
    robot_size_side = 0.07;     % in meters
    resolution = 10;            % 10cm x 10cm grid cells, 100 means 1cm x 1cm grid cells, so beware!
    k = resolution/100;
    
    % Create a binary occupancy map with the specified width, height, and resolution
    simplegrid = binaryOccupancyMap(map_width, map_height, resolution);


    % Note setOccupancy is in cm, [y, x] from upper left corner
    % End room (C)
    simplegrid.setOccupancy(round([473+227 582] * k), true(round(24*k), round(986.5*k)), 'grid')                % Upper wall
    simplegrid.setOccupancy(round([(473+227+1555-20), 582] * k), true(round(24*k), round((986.5)*k)), 'grid')   % Lower wall
    simplegrid.setOccupancy(round([473+227, (582+986.5)] * k), true(round(1555*k), round(24*k)), 'grid')        % Right wall
    
    simplegrid.setOccupancy(round([473+227-24, 582] * k), true(round((123+24)*k), round(24*k)), 'grid')         % Left wall, upper
    simplegrid.setOccupancy(round([473+227+123+97, 582] * k), true(round((1555-189)*k), round(24*k)), 'grid')   % Left wall, lower
    

    % Center rooms
    simplegrid.setOccupancy(round([473+227 582+986.5+24+159+657+191] * k), true(round(1555*k), round(1827*k)), 'grid')            % 009C       
    simplegrid.setOccupancy(round([473+227 582+986.5+24+159] * k), true(round(1555*k), round(657*k)), 'grid')                     % Area between two long corridors
    simplegrid.setOccupancy(round([473+227+203 582+986.5+24+159] * k), false(round(84*k), round(300*k)), 'grid')                  % Door 1 Toilets, upper
    simplegrid.setOccupancy(round([473+227+203+84+45.5 582+986.5+24+159] * k), false(round(84*k), round(300*k)), 'grid')          % Door 2 Toilets, lower
    simplegrid.setOccupancy(round([473+227+203+84+45.5+84+192.5 582+986.5+24+159] * k), false(round(104*k), round(22*k)), 'grid') % Door 3 Unknown room
    simplegrid.setOccupancy(round([473+227+1555-110 582+24+986.5] * k), true(round(110*k), round(16*k)), 'grid')                  % Door 4 Down Left
    simplegrid.setOccupancy(round([473+227+1555-110 582+24+986.5+159-20] * k), true(round(110*k), round(16*k)), 'grid')           % Door 5 Down Right
    

    % Doors and indents in hallway infront of beginning (A)
    simplegrid.setOccupancy(round([473+227+1555-110 582+24+986.5+159+657] * k), true(round(110*k), round(16*k)), 'grid')                                    % Door 1 Beginning left
    simplegrid.setOccupancy(round([473+227+1555-110 582+24+986.5+159+657+191-16] * k), true(round(110*k), round(16*k)), 'grid')                             % Door 2 Beginning right
    simplegrid.setOccupancy(round([473+227 582+24+986.5+159+657] * k), true(round(41*k), round(10*k)), 'grid')                                              % Small indent close to upper kitchen
    simplegrid.setOccupancy(round([473+227+41+146 582+24+986.5+159+657-14.5] * k), false(round(91*k), round(20*k)), 'grid')                                 % Dør 1 upper
    simplegrid.setOccupancy(round([473+227+41+146+91+172.5 582+24+986.5+159+657-14.5] * k), false(round(93.5*k), round(20*k)), 'grid')                      % Dør 2
    simplegrid.setOccupancy(round([473+227+41+146+91+172.5+93.5+58 582+24+986.5+159+657-14.5] * k), false(round(101*k), round(20*k)), 'grid')               % Dør 3
    simplegrid.setOccupancy(round([473+227+41+146+91+172.5+93.5+58+101+272 582+24+986.5+159+657-14.5] * k), false(round(91*k), round(20*k)), 'grid')        % Dør 4
    simplegrid.setOccupancy(round([473+227+41+146+91+172.5+93.5+58+101+272+91+50 582+24+986.5+159+657-14.5] * k), false(round(91*k), round(20*k)), 'grid')  % Dør 5 lower

    simplegrid.setOccupancy(round([473+227 582+24+986.5+159+657-(25.5-6.5)-14-150] * k), false(round((14+5.5)*k), round(150*k)), 'grid')                    % Upper kitchen
    simplegrid.setOccupancy(round([473+227 582+24+986.5+159+657-(25.5-6.5)-14-150-14] * k), false(round((10)*k), round(150*k)), 'grid')                     % Upper kitchen

    simplegrid.setOccupancy(round([473+227-32.5 582+24+986.5+159+46] * k), true(round((32.5)*k), round(90.5*k)), 'grid')                                    % Trashcan upper corridor


    % Upper rooms and lockers
    simplegrid.setOccupancy(round([0 582] * k), true(round((473)*k), round(24*k)), 'grid')                                      % Upper wall left
    simplegrid.setOccupancy(round([0 582] * k), true(round((473-19)*k), round((24+109.5+359)*k)), 'grid')                       % First locker 
    simplegrid.setOccupancy(round([0 582+24+109.5+359+240] * k), true(round((473-19)*k), round(5500*k)), 'grid')                % Remove area between Locker 1 and 2
    simplegrid.setOccupancy(round([0 582+24+109.5+359+240+359] * k), false(round((473-19)*k), round(240*k)), 'grid')            % Remove area between Locker 2 and 3
    simplegrid.setOccupancy(round([0 582+24+109.5+359+240+359+240+359] * k), false(round((473-19)*k), round(240*k)), 'grid')    % Remove area between Locker 3 and 4
    simplegrid.setOccupancy(round([0 582+24+109.5] * k), false(round((473-19-50)*k), round(2200*k)), 'grid')                    % Remove area behind all lockers
    
    % Area (B) to (C)
    simplegrid.setOccupancy(round([473-19 582+10] * k), true(round((29.5)*k), round((114.5)*k)), 'grid')                        % Door 1 B-C
    simplegrid.setOccupancy(round([473-19 582+10] * k), false(round((20)*k), round((114.5)*k)), 'grid')                         % Behind door 1 B-C
    simplegrid.setOccupancy(round([473+227-29.5 582+10] * k), true(round((29.5)*k), round((114.5)*k)), 'grid')                  % Door 2 B-C
    simplegrid.setOccupancy(round([473+227-19.5 582+10] * k), false(round((20)*k), round((114.5)*k)), 'grid')                   % Behind door 2 B-C
    simplegrid.setOccupancy(round([473+227-20 582+10+114.5+263] * k), true(round((20)*k), round((198)*k)), 'grid')              % Radiator B-C
    simplegrid.setOccupancy(round([473+227-10 582+10+114.5+263+198+20] * k), true(round((10)*k), round((25.5)*k)), 'grid')      % Indent near radiater B
    simplegrid.setOccupancy(round([473-70 582+24+109.5-10] * k), false(round((70)*k), round((10)*k)), 'grid')                   % Indent between Locker 1 and wall


    % Right rooms
    simplegrid.setOccupancy(round([0 4588] * k), true(round(3000*k), round(1600*k)), 'grid')    % Giant right wall (labs)
    
    % Lower rooms / Wall / Indents
    simplegrid.setOccupancy(round([473+227+1555+211 582+24+986.5+159+657+99.5+115+40] * k), true(round(502*k), round(2713*k)), 'grid')          % Room to the right of (A)
    simplegrid.setOccupancy(round([473+227+1555+211 582] * k), true(round(1000*k), round((24+986.5+159+657-10)*k)), 'grid')                     % Room to the left of (A)
    simplegrid.setOccupancy(round([473+227+1555+211 582+24+986.5+159+657-10-300.2] * k), false(round(50.5*k), round((303)*k)), 'grid')          % Small indent in room to the left of (A)
    % simplegrid.setOccupancy(round([473+227+1555+211+50.5 582+24+986.5+159+657-10-300.2+163] * k), false(round(300*k), round((90)*k)), 'grid')   % Removing area behind glass (Somebody put a board bedin the glass, so unnescesary)


    % Lower kitchen
    simplegrid.setOccupancy(round([473+227+1555-25.5 582+24+986.5+159+165] * k), false(round(25.5*k), round((83)*k)), 'grid')                               % Door near lower kitchen
    simplegrid.setOccupancy(round([473+227+10+1555-(17+5.5+52) 582+24+986.5+159+165+83+141] * k), false(round((17+5.5+52)*k), round((236.5)*k)), 'grid')    % Remove area for lower kitchen
    simplegrid.setOccupancy(round([473+227+10+1555-(19.5+5.5)-10 582+24+986.5+159+165+83+141] * k), true(round((19.5+5.5)*k), round((20)*k)), 'grid')       % Left big indent
    simplegrid.setOccupancy(round([473+227+10+1555-(19.5+5.5) 582+24+986.5+159+165+83+141] * k), true(round((5.5)*k), round((20+12)*k)), 'grid')            % Left small indent
    simplegrid.setOccupancy(round([473+227+10+1555-(17+5.5) 582+24+986.5+159+165+83+141+236.5-12] * k), true(round((5.5)*k), round((12)*k)), 'grid')        % Right indent

    
    % Udenfor boks, så der ikke dannes punkter der
    % simplegrid.setOccupancy(round([675 4588] * k), true(round(2227*k), round(1530*k)), 'grid')
    
    simplegrid_noninf = copy(simplegrid);                                                           % Copy map before inflating for the MCL
    simplegrid_noninf.setOccupancy(round([0 2850] * k), true(round(3000*k), round(2000*k)), 'grid') % Remove the entire right area, just for MCL

    % Rotate the map to match the orientation of the robot's coordinate system (x-axis pointing forward, y-axis pointing left)
    occMatrix_noninf = occupancyMatrix(simplegrid_noninf);
    occMatrix_noninf_Rot = rot90(occMatrix_noninf, 3);
    simplegrid_noninf_Rot = binaryOccupancyMap(occMatrix_noninf_Rot, resolution);

    % Inflate the map to account for the robot's size + 25cm safety margin
    simplegrid.inflate(robot_size_side + 0.25)

    % Rotate the map to match the orientation of the robot's coordinate system (x-axis pointing forward, y-axis pointing left)
    occMatrix = occupancyMatrix(simplegrid);
    occMatrixRot = rot90(occMatrix, 3);
    simplegridRot = binaryOccupancyMap(occMatrixRot, resolution);

    % Create a PRM planner and set the number of nodes to 700
    prm = mobileRobotPRM(simplegridRot); 
    prm.NumNodes = 700;

    % For debugging and testing
    % prm = mobileRobotPRM(simplegrid_noninf); % create prm planner
    % prm.NumNodes = 1;
    % prm.show() % show path
end

% For testing
% [prm, simplegrid_noninf_Rot] = V2_PRMtask();