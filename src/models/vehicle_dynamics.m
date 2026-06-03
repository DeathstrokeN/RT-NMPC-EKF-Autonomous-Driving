function xdot = vehicle_dynamics(x,u,p,dist)
%VEHICLE_DYNAMICS Dynamic bicycle model with linear tire forces.
% x = [X Y psi vx vy r]'; u = [delta ax]'.
if nargin < 4
    dist = [0;0;0];
end
m=p.vehicle.m; Iz=p.vehicle.Iz; lf=p.vehicle.lf; lr=p.vehicle.lr;
Cf=p.vehicle.Cf; Cr=p.vehicle.Cr;
psi=x(3); vx=max(x(4),0.5); vy=x(5); r=x(6);
delta = clamp(u(1),-p.vehicle.delta_max,p.vehicle.delta_max);
ax = clamp(u(2),p.vehicle.a_min,p.vehicle.a_max);

alpha_f = delta - atan2(vy + lf*r, vx);
alpha_r = -atan2(vy - lr*r, vx);
Fyf = Cf*alpha_f;
Fyr = Cr*alpha_r;

xdot = zeros(6,1);
xdot(1) = vx*cos(psi) - vy*sin(psi);
xdot(2) = vx*sin(psi) + vy*cos(psi);
xdot(3) = r;
xdot(4) = ax + dist(1);
xdot(5) = (Fyf + Fyr)/m - r*vx + dist(2);
xdot(6) = (lf*Fyf - lr*Fyr)/Iz + dist(3);
end
