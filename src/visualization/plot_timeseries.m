function plot_timeseries(log,p,filename)
figure('Color','w','Position',[100 100 1100 750]);
t=tiledlayout(4,1,'TileSpacing','compact','Padding','compact');
nexttile; plot(log.t,log.x(4,:),'LineWidth',1.8); hold on; plot(log.t,log.vref,'--','LineWidth',1.5); grid on; ylabel('v_x [m/s]'); legend('Actual speed','Adaptive v_{ref}');
nexttile; plot(log.t,rad2deg(log.u(1,:)),'LineWidth',1.8); grid on; ylabel('\delta [deg]');
nexttile; plot(log.t,log.u(2,:),'LineWidth',1.8); yline(p.vehicle.a_min,'--'); grid on; ylabel('a_x [m/s^2]'); legend('Acceleration','Limit');
nexttile; stairs(log.t,log.mode,'LineWidth',1.8); grid on; ylabel('Safety mode'); xlabel('Time [s]'); yticks(0:3); yticklabels({'nominal','caution','brake','emergency'});
t.Title.String='Controller signals and safety-aware braking behavior';
if nargin>2 && ~isempty(filename), exportgraphics(gcf,filename,'Resolution',220); end
end
