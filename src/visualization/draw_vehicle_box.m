function draw_vehicle_box(pose,L,W,color,alpha)
if nargin<5, alpha=0.7; end
x=pose(1); y=pose(2); psi=pose(3);
R=[cos(psi) -sin(psi); sin(psi) cos(psi)];
pts=[ L/2  W/2; L/2 -W/2; -L/2 -W/2; -L/2 W/2]';
pts=R*pts+[x;y];
patch(pts(1,:),pts(2,:),color,'FaceAlpha',alpha,'EdgeColor',color*0.6,'HandleVisibility','off');
front=R*[L/2;0]+[x;y];
plot([x front(1)],[y front(2)],'Color',color,'LineWidth',1.2,'HandleVisibility','off');
end
