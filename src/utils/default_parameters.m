function p = default_parameters()
%DEFAULT_PARAMETERS Vehicle, controller, EKF and safety parameters.

p.dt = 0.05;
p.T  = 28.0;
p.N  = round(p.T/p.dt);

% Vehicle model parameters
p.vehicle.m  = 1575;
p.vehicle.Iz = 2875;
p.vehicle.lf = 1.20;
p.vehicle.lr = 1.60;
p.vehicle.L  = p.vehicle.lf + p.vehicle.lr;
p.vehicle.Cf = 80000;
p.vehicle.Cr = 80000;
p.vehicle.length = 4.6;
p.vehicle.width  = 1.9;
p.vehicle.v_min = 0.0;
p.vehicle.v_max = 16.0;
p.vehicle.delta_max = deg2rad(32);
p.vehicle.ddelta_max = deg2rad(42);
p.vehicle.a_min = -6.5;
p.vehicle.a_max = 2.4;

% Road / lane parameters
p.road.lane_width = 3.6;
p.road.boundary = 5.4;

% Controller and safety
p.ctrl.lookahead = 22.0;
p.ctrl.k_y = 0.45;
p.ctrl.k_psi = 1.20;
p.ctrl.k_delta = 0.55;
p.ctrl.nominal_speed = 11.5;
p.ctrl.min_speed = 0.8;
p.ctrl.lane_change_rate = 0.52;
p.ctrl.brake_ttc = 3.5;
p.ctrl.emergency_ttc = 1.7;
p.ctrl.comfort_decel = -3.0;
p.ctrl.emergency_decel = -6.0;
p.ctrl.obstacle_reaction_range = 34.0;

% Inflated obstacle safety radius. This is deliberately conservative.
p.safety.vehicle_radius = hypot(p.vehicle.length/2,p.vehicle.width/2);
% Circular radius used only for visualization and regression. The controller
% also uses a longitudinal TTC margin for car-like obstacles.
p.safety.d_safe = 2.75;
p.safety.longitudinal_margin = 6.20;
p.safety.lateral_margin = 2.75;
p.safety.required_clearance = 0.30;

% Sensor noise
p.sensor.gps_sigma = 0.45;
p.sensor.yaw_sigma = deg2rad(1.5);
p.sensor.v_sigma = 0.16;
p.sensor.r_sigma = deg2rad(0.8);

% EKF covariance
p.ekf.Q = diag([0.08 0.08 deg2rad(0.3) 0.18 0.12 deg2rad(0.5)].^2);
p.ekf.R = diag([p.sensor.gps_sigma p.sensor.gps_sigma p.sensor.yaw_sigma p.sensor.v_sigma p.sensor.r_sigma].^2);
p.ekf.P0 = diag([0.7 0.7 deg2rad(4) 0.5 0.3 deg2rad(3)].^2);
end
