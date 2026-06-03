function animate_demo(log,scenario,p,filename)
figure('Color','w','Position',[100 100 1000 560]);
xx=linspace(0,scenario.x_end,800); yc=arrayfun(scenario.centerline,xx);
for k=1:5:numel(log.t)
    clf; hold on; grid on; axis equal;
    plot(xx,yc,'k--','LineWidth',1.0,'DisplayName','Road centerline');
    plot(xx,yc+p.road.lane_width,'Color',[0.65 0.65 0.65],'LineWidth',0.8,'DisplayName','Lane boundaries');
    plot(xx,yc-p.road.lane_width,'Color',[0.65 0.65 0.65],'LineWidth',0.8,'HandleVisibility','off');
    plot(xx,yc+p.road.boundary,'k','LineWidth',1.1,'DisplayName','Road limits');
    plot(xx,yc-p.road.boundary,'k','LineWidth',1.1,'HandleVisibility','off');
    plot(log.z(1,1:k),log.z(2,1:k),'.','Color',[0.78 0.78 0.78],'DisplayName','Noisy GPS');
    plot(log.xhat(1,1:k),log.xhat(2,1:k),'b:','LineWidth',1.2,'DisplayName','EKF estimate');
    plot(log.x(1,1:k),log.x(2,1:k),'r','LineWidth',2.0,'DisplayName','Ego trajectory');
    obs=obstacle_states(log.t(k),scenario);
    for i=1:numel(obs)
        draw_vehicle_box([obs(i).x;obs(i).y;obs(i).psi],obs(i).length,obs(i).width,[0.1 0.1 0.1],0.45);
        viscircles([obs(i).x obs(i).y],p.safety.d_safe,'Color',[0.2 0.2 0.2],'LineStyle',':','LineWidth',0.6);
    end
    draw_vehicle_box(log.x([1 2 3],k),p.vehicle.length,p.vehicle.width,[0.9 0.05 0.05],0.8);
    xlim([max(-10,log.x(1,k)-22) min(scenario.x_end,log.x(1,k)+55)]); ylim([-10 10]);
    title(sprintf('t=%.1f s | mode=%d | v=%.1f m/s | a=%.1f m/s^2',log.t(k),log.mode(k),log.x(4,k),log.u(2,k)));
    xlabel('X [m]'); ylabel('Y [m]'); legend('Location','southoutside','NumColumns',4);
    drawnow;
    frame=getframe(gcf); [im,map]=rgb2ind(frame2im(frame),256);
    if k==1
        imwrite(im,map,filename,'gif','LoopCount',inf,'DelayTime',0.05);
    else
        imwrite(im,map,filename,'gif','WriteMode','append','DelayTime',0.05);
    end
end
end
