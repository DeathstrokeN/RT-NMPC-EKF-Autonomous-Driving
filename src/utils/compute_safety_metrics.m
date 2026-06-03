function metrics = compute_safety_metrics(log,p,scenario)
minClear = inf;
minTTC = inf;
for k=1:numel(log.t)
    obs = obstacle_states(log.t(k),scenario);
    X=log.x(1,k); Y=log.x(2,k); vx=max(log.x(4,k),0.1);
    for i=1:numel(obs)
        d = hypot(X-obs(i).x,Y-obs(i).y) - p.safety.d_safe;
        minClear = min(minClear,d);
        dx = obs(i).x-X;
        if dx>0
            vrel=max(vx-obs(i).v,0.1);
            minTTC=min(minTTC,dx/vrel);
        end
    end
end
metrics.minClearance = minClear;
metrics.minTTC = minTTC;
end
