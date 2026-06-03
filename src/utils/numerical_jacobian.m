function J = numerical_jacobian(fun,x)
n = numel(x);
y0 = fun(x);
m = numel(y0);
J = zeros(m,n);
eps0 = 1e-5;
for i=1:n
    dx = zeros(n,1); dx(i)=eps0*max(1,abs(x(i)));
    yp = fun(x+dx);
    ym = fun(x-dx);
    J(:,i) = (yp-ym)/(2*dx(i));
end
end
