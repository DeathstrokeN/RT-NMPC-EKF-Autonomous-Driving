function plot_overview(log,scenario,p,filename)
figure('Color','w','Position',[100 100 1200 650]); hold on; grid on; axis equal;
xx=linspace(0,scenario.x_end,800); yc=arrayfun(scenario.centerline,xx);
plot(xx,yc,'k--','LineWidth',1.2,'DisplayName','Road centerline');
plot(xx,yc+p.road.lane_width,'Color',[0.6 0.6 0.6],'LineWidth',0.8,'DisplayName','Lane boundary');
plot(xx,yc-p.road.lane_width,'Color',[0.6 0.6 0.6],'LineWidth',0.8,'HandleVisibility','off');
plot(xx,yc+p.road.boundary,'k-','LineWidth',1.3,'DisplayName','Road limits');
plot(xx,yc-p.road.boundary,'k-','LineWidth',1.3,'HandleVisibility','off');
plot(log.z(1,:),log.z(2,:),'.','Color',[0.8 0.8 0.8],'DisplayName','Noisy GPS');
plot(log.xhat(1,:),log.xhat(2,:),'b:','LineWidth',1.4,'DisplayName','EKF estimate');
plot(log.x(1,:),log.x(2,:),'r','LineWidth',2.2,'DisplayName','Ego vehicle trajectory');
for ti=[0 8 16 24]
    obs=obstacle_states(ti,scenario);
    for i=1:numel(obs)
        draw_vehicle_box([obs(i).x;obs(i).y;obs(i).psi],obs(i).length,obs(i).width,[0.2 0.2 0.2],0.22);
    end
end
for k=1:round(numel(log.t)/9):numel(log.t)
    draw_vehicle_box(log.x([1 2 3],k),p.vehicle.length,p.vehicle.width,[0.9 0.1 0.1],0.55);
end
xlabel('X [m]'); ylabel('Y [m]'); title('Safety-aware NMPC demo: braking + obstacle avoidance + EKF');
legend('Location','southoutside','NumColumns',4);
if nargin>3 && ~isempty(filename)
    exportgraphics(gcf,filename,'Resolution',220);
end
end
