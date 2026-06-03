function [u,info] = safety_aware_nmpc_controller(xhat,u_prev,t,scenario,p)
%SAFETY_AWARE_NMPC_CONTROLLER Lightweight NMPC-style feedback law.
% The code is dependency-free and real-time safe. It uses the same ingredients
% as the report NMPC: Frenet tracking, input constraints, input-rate limits,
% obstacle-aware speed adaptation and emergency braking.
%
% For a full CasADi/acados implementation, replace this function by a multiple
% shooting nonlinear program using the equations documented in docs/report.tex.

[ey, epsi, yroad, psiref] = frenet_errors(xhat, scenario);
s = xhat(1);
ycorr = yroad + safe_corridor_reference(s + p.ctrl.lookahead, scenario);
ey_corr = xhat(2) - ycorr;
[vref, mode, minTTC] = safety_supervisor(xhat,t,scenario,p);

% Lateral NMPC-like stabilizing control around the safe corridor.
delta_des = psiref - p.ctrl.k_y*ey_corr - p.ctrl.k_psi*epsi - p.ctrl.k_delta*xhat(6);
delta_des = wrapToPiLocal(delta_des);

% Longitudinal control with explicit braking priority.
a_des = 0.65*(vref - xhat(4));
if mode == 2
    a_des = min(a_des,p.ctrl.comfort_decel);
elseif mode == 3
    a_des = p.ctrl.emergency_decel;
end

% Hard input and rate constraints.
ddelta = clamp(delta_des - u_prev(1), -p.vehicle.ddelta_max*p.dt, p.vehicle.ddelta_max*p.dt);
delta = clamp(u_prev(1) + ddelta, -p.vehicle.delta_max, p.vehicle.delta_max);
a = clamp(a_des, p.vehicle.a_min, p.vehicle.a_max);
u = [delta; a];

info = struct('ey',ey,'epsi',epsi,'ycorr',ycorr,'vref',vref,'mode',mode,'minTTC',minTTC);
end
