function obs = obstacle_states(t, scenario)
% Returns obstacle Cartesian positions and shapes at time t.
obs = scenario.obstacles;
for i=1:numel(obs)
    s = obs(i).s0 + obs(i).v*t;
    yc = scenario.centerline(s) + obs(i).lane;
    obs(i).x = s;
    obs(i).y = yc;
    obs(i).psi = atan2(scenario.centerline_d(s),1.0);
end
end
