function yref = safe_corridor_reference(s, scenario)
% Smooth interpolation of a collision-free corridor.
yref = interp1(scenario.safeCorridorS, scenario.safeCorridorY, s, 'pchip', 'extrap');
end
