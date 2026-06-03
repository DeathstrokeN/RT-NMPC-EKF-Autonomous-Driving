function plot_estimation(log,filename)
figure('Color','w','Position',[100 100 1000 700]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
nexttile; hold on; grid on; axis equal;
plot(log.z(1,:),log.z(2,:),'.','Color',[0.75 0.75 0.75],'DisplayName','Noisy GPS');
plot(log.x(1,:),log.x(2,:),'r','LineWidth',2,'DisplayName','True trajectory');
plot(log.xhat(1,:),log.xhat(2,:),'b--','LineWidth',1.5,'DisplayName','EKF estimate');
xlabel('X [m]'); ylabel('Y [m]'); legend('Location','best'); title('State estimation with noisy measurements');
nexttile; hold on; grid on;
ex=log.xhat(1,:)-log.x(1,:); ey=log.xhat(2,:)-log.x(2,:);
plot(log.t,ex,'LineWidth',1.4,'DisplayName','X error'); plot(log.t,ey,'LineWidth',1.4,'DisplayName','Y error');
xlabel('Time [s]'); ylabel('Error [m]'); legend('Location','best');
if nargin>1 && ~isempty(filename), exportgraphics(gcf,filename,'Resolution',220); end
end
