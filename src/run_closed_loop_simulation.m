function log = run_closed_loop_simulation(p,scenario)
N=p.N; dt=p.dt;
x = [0; scenario.centerline(0); atan2(scenario.centerline_d(0),1); 8.0; 0; 0];
xhat = x + [0.3;-0.25;deg2rad(1.5);0.2;0;deg2rad(0.3)];
P = p.ekf.P0;
u = [0;0];

fields = {'t','x','xhat','z','u','ey','epsi','vref','mode','minTTC'};
for f=1:numel(fields), log.(fields{f})=[]; end
log.x=zeros(6,N); log.xhat=zeros(6,N); log.z=zeros(5,N); log.u=zeros(2,N);
log.t=zeros(1,N); log.ey=zeros(1,N); log.epsi=zeros(1,N); log.vref=zeros(1,N); log.mode=zeros(1,N); log.minTTC=zeros(1,N);

for k=1:N
    t=(k-1)*dt;
    [u,info] = safety_aware_nmpc_controller(xhat,u,t,scenario,p);
    % Small bounded disturbances: crosswind and longitudinal uncertainty.
    dist = [0.10*sin(0.4*t); 0.08*sin(0.9*t+0.4); deg2rad(0.12)*sin(0.6*t)];
    x = rk4_step(x,u,dt,p,dist);
    z = simulate_measurements(x,p);
    [xhat,P] = ekf_predict(xhat,P,u,p);
    [xhat,P] = ekf_update(xhat,P,z,p);

    log.t(k)=t; log.x(:,k)=x; log.xhat(:,k)=xhat; log.z(:,k)=z; log.u(:,k)=u;
    log.ey(k)=info.ey; log.epsi(k)=info.epsi; log.vref(k)=info.vref; log.mode(k)=info.mode; log.minTTC(k)=info.minTTC;
    if x(1) > scenario.x_end, log = trim_log(log,k); break; end
end
end

function log = trim_log(log,k)
fn = fieldnames(log);
for i=1:numel(fn)
    A=log.(fn{i});
    if ismatrix(A) && size(A,2)>=k
        log.(fn{i}) = A(:,1:k);
    end
end
end
