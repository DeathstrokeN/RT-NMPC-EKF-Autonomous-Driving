function z = simulate_measurements(x,p)
z = [x(1) + p.sensor.gps_sigma*randn;
     x(2) + p.sensor.gps_sigma*randn;
     x(3) + p.sensor.yaw_sigma*randn;
     x(4) + p.sensor.v_sigma*randn;
     x(6) + p.sensor.r_sigma*randn];
z(3) = wrapToPiLocal(z(3));
end
