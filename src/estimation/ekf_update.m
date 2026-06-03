function [xhat,P] = ekf_update(xhat,P,z,p)
% Measurements: [X Y psi vx r]'.
h = [xhat(1); xhat(2); xhat(3); xhat(4); xhat(6)];
H = [1 0 0 0 0 0;
     0 1 0 0 0 0;
     0 0 1 0 0 0;
     0 0 0 1 0 0;
     0 0 0 0 0 1];
y = z - h;
y(3) = wrapToPiLocal(y(3));
S = H*P*H' + p.ekf.R;
K = P*H'/S;
xhat = xhat + K*y;
xhat(3) = wrapToPiLocal(xhat(3));
P = (eye(6)-K*H)*P*(eye(6)-K*H)' + K*p.ekf.R*K';
P = 0.5*(P+P');
end
