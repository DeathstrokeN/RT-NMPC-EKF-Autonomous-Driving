function [vref, mode, minTTC] = safety_supervisor(xhat,t,scenario,p)
%SAFETY_SUPERVISOR Conservative speed adaptation and emergency braking.
% It predicts objects in front of the ego vehicle. If the lateral corridor is
% not yet clear, velocity is reduced using a TTC law.
obs = obstacle_states(t,scenario);
X=xhat(1); Y=xhat(2); vx=max(xhat(4),0.1);
vref = p.ctrl.nominal_speed;
mode = 0; % 0 nominal, 1 caution, 2 braking, 3 emergency
minTTC = inf;
for i=1:numel(obs)
    dx = obs(i).x - X;
    dy = obs(i).y - Y;
    if dx > -3 && dx < p.ctrl.obstacle_reaction_range
        lateralRisk = abs(dy) < p.safety.lateral_margin;
        if lateralRisk
            vrel = max(vx - obs(i).v,0.1);
            ttc = max(dx - p.safety.longitudinal_margin,0.1)/vrel;
            minTTC = min(minTTC,ttc);
            if ttc < p.ctrl.emergency_ttc
                vref = min(vref,p.ctrl.min_speed);
                mode = max(mode,3);
            elseif ttc < p.ctrl.brake_ttc
                vref = min(vref,max(p.ctrl.min_speed,obs(i).v + 0.8));
                mode = max(mode,2);
            else
                vref = min(vref,8.0);
                mode = max(mode,1);
            end
        end
    end
end
end
