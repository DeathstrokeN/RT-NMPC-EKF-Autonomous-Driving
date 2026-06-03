function [ey, epsi, yref, psiref] = frenet_errors(x, scenario)
%FRENET_ERRORS Approximate Frenet error using the x-coordinate as path abscissa.
X = x(1); Y = x(2); psi = x(3);
yref = scenario.centerline(X);
dydx = scenario.centerline_d(X);
psiref = atan2(dydx,1.0);
normal = [-sin(psiref); cos(psiref)];
err = [X;Y] - [X;yref];
ey = normal.'*err;
epsi = wrapToPiLocal(psi - psiref);
end
