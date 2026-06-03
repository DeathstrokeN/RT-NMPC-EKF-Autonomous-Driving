function scenario = urban_braking_scenario(p)
%URBAN_BRAKING_SCENARIO Curved urban road with static and moving vehicles.

scenario.name = 'Urban obstacle avoidance with braking and lane changes';
scenario.x_end = 205;
scenario.centerline = @(x) 1.05*sin(0.035*x) + 0.45*sin(0.085*x + 0.7);
scenario.centerline_d = @(x) 1.05*0.035*cos(0.035*x) + 0.45*0.085*cos(0.085*x + 0.7);

% Obstacles are represented in road coordinates: [s, lane_offset, speed]
% Lane offset 0 = ego lane, +lane_width = left lane, -lane_width = right lane.
lw = p.road.lane_width;
scenario.obstacles(1) = struct('type','static_car','s0',44,'lane',0,'v',0,'length',4.8,'width',2.1);
scenario.obstacles(2) = struct('type','road_work','s0',78,'lane',lw,'v',0,'length',6.0,'width',2.2);
scenario.obstacles(3) = struct('type','slow_vehicle','s0',111,'lane',0,'v',5.2,'length',4.8,'width',2.1);
scenario.obstacles(4) = struct('type','static_car','s0',151,'lane',-lw,'v',0,'length',4.8,'width',2.1);
scenario.obstacles(5) = struct('type','static_car','s0',174,'lane',0,'v',0,'length',4.8,'width',2.1);

% Pre-planned safe corridor used as reference candidate for the NMPC.
% The online controller still checks predicted safety and brakes if needed.
scenario.safeCorridorS = [0 24 35 62 70 94 106 135 143 162 169 190 205];
scenario.safeCorridorY = [0  0 lw lw 0  0 -lw -lw 0   0  lw  lw  0];
end
