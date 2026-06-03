function xn = rk4_step(x,u,dt,p,dist)
if nargin < 5, dist = [0;0;0]; end
k1 = vehicle_dynamics(x,u,p,dist);
k2 = vehicle_dynamics(x+0.5*dt*k1,u,p,dist);
k3 = vehicle_dynamics(x+0.5*dt*k2,u,p,dist);
k4 = vehicle_dynamics(x+dt*k3,u,p,dist);
xn = x + dt/6*(k1+2*k2+2*k3+k4);
xn(3) = wrapToPiLocal(xn(3));
xn(4) = clamp(xn(4),p.vehicle.v_min,p.vehicle.v_max);
end
