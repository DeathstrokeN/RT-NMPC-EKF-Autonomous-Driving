function [xhat,P] = ekf_predict(xhat,P,u,p)
%EKF_PREDICT Numerical Jacobian EKF prediction.
dt = p.dt;
f = @(xx) rk4_step(xx,u,dt,p,[0;0;0]);
F = numerical_jacobian(f,xhat);
xhat = f(xhat);
P = F*P*F' + p.ekf.Q;
P = 0.5*(P+P');
end
