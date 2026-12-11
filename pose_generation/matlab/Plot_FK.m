% plot robot arm at joint angles 0 
% (or whatever joint angle you need)

%% JOINT ANGLES
q_input = input("Enter in joint angles in degrees (format [0 0 0 0 0 0]): ");
q = deg2rad(q_input);
b_height = 0;
%% DH PARAMS
% change based on workspace ratio calculations
a = [0.0577875, 0.616]; % link 1 x-offset & 2 lengths (m)
d = [0.141675 + b_height, 0.1814, 0.138]; % measured 2026-12-05 (m): pegboard top to J2 axis (+ pegboard), J3 to J5 axis, J5 axis to lens centre along J6 (96 + 42)

cam_axis = [1;0;0];
FK_0 = FK(q, a, d);
pts_0 = [FK_0.O0, FK_0.O0_1, FK_0.O0_2, FK_0.O0_3, FK_0.O0_4, FK_0.O0_5, FK_0.O0_6];

figure(3)
clf;


% Create the plot here
% plot points for the robot and the lines that connect them
%plot3(0,0,0,pts(1,:),'.-k','LineWidth',3,'MarkerSize',20)
plot3(pts_0(1,:),pts_0(2,:),pts_0(3,:),'.-k','LineWidth',3,'MarkerSize',20)

hold on

% labeling p as before
offset = 0.08; %displacement of text
text(FK_0.P0(1)+offset,FK_0.P0(2)+offset,FK_0.P0(3)+offset,'p')

% Length for frame axis vectors
scale = .25; 

%Plotting frame 0 green
quiver3(zeros(3,1),zeros(3,1),zeros(3,1),[scale;0;0],[0;scale;0],[0;0;scale],'g')
% quiver3 draws a set of arrows in 3D space

%Plotting frame 1 blue
quiver3(FK_0.H0_1(1,4),FK_0.H0_1(2,4),FK_0.H0_1(3,4),scale*FK_0.H0_1(1,1),scale*FK_0.H0_1(2,1),scale*FK_0.H0_1(3,1),'b')
quiver3(FK_0.H0_1(1,4),FK_0.H0_1(2,4),FK_0.H0_1(3,4),scale*FK_0.H0_1(1,2),scale*FK_0.H0_1(2,2),scale*FK_0.H0_1(3,2),'b')
quiver3(FK_0.H0_1(1,4),FK_0.H0_1(2,4),FK_0.H0_1(3,4),scale*FK_0.H0_1(1,3),scale*FK_0.H0_1(2,3),scale*FK_0.H0_1(3,3),'b')

%Plotting frame 2 magenta
quiver3(FK_0.H0_2(1,4),FK_0.H0_2(2,4),FK_0.H0_2(3,4),scale*FK_0.H0_2(1,1),scale*FK_0.H0_2(2,1),scale*FK_0.H0_2(3,1),'m')
quiver3(FK_0.H0_2(1,4),FK_0.H0_2(2,4),FK_0.H0_2(3,4),scale*FK_0.H0_2(1,2),scale*FK_0.H0_2(2,2),scale*FK_0.H0_2(3,2),'m')
quiver3(FK_0.H0_2(1,4),FK_0.H0_2(2,4),FK_0.H0_2(3,4),scale*FK_0.H0_2(1,3),scale*FK_0.H0_2(2,3),scale*FK_0.H0_2(3,3),'m')

%Plotting frame 3 yellow
quiver3(FK_0.H0_3(1,4),FK_0.H0_3(2,4),FK_0.H0_3(3,4),scale*FK_0.H0_3(1,1),scale*FK_0.H0_3(2,1),scale*FK_0.H0_3(3,1),'y')
quiver3(FK_0.H0_3(1,4),FK_0.H0_3(2,4),FK_0.H0_3(3,4),scale*FK_0.H0_3(1,2),scale*FK_0.H0_3(2,2),scale*FK_0.H0_3(3,2),'y')
quiver3(FK_0.H0_3(1,4),FK_0.H0_3(2,4),FK_0.H0_3(3,4),scale*FK_0.H0_3(1,3),scale*FK_0.H0_3(2,3),scale*FK_0.H0_3(3,3),'y')

%Plotting frame 4 cyan
quiver3(FK_0.H0_4(1,4),FK_0.H0_4(2,4),FK_0.H0_4(3,4),scale*FK_0.H0_4(1,1),scale*FK_0.H0_4(2,1),scale*FK_0.H0_4(3,1),'c')
quiver3(FK_0.H0_4(1,4),FK_0.H0_4(2,4),FK_0.H0_4(3,4),scale*FK_0.H0_4(1,2),scale*FK_0.H0_4(2,2),scale*FK_0.H0_4(3,2),'c')
quiver3(FK_0.H0_4(1,4),FK_0.H0_4(2,4),FK_0.H0_4(3,4),scale*FK_0.H0_4(1,3),scale*FK_0.H0_4(2,3),scale*FK_0.H0_4(3,3),'c')

%Plotting frame 5 black
quiver3(FK_0.H0_5(1,4),FK_0.H0_5(2,4),FK_0.H0_5(3,4),scale*FK_0.H0_5(1,1),scale*FK_0.H0_5(2,1),scale*FK_0.H0_5(3,1),'k')
quiver3(FK_0.H0_5(1,4),FK_0.H0_5(2,4),FK_0.H0_5(3,4),scale*FK_0.H0_5(1,2),scale*FK_0.H0_5(2,2),scale*FK_0.H0_5(3,2),'k')
quiver3(FK_0.H0_5(1,4),FK_0.H0_5(2,4),FK_0.H0_5(3,4),scale*FK_0.H0_5(1,3),scale*FK_0.H0_5(2,3),scale*FK_0.H0_5(3,3),'k')


%% End-effector camera axis
% End-effector X axis - red
quiver3(FK_0.P0(1),FK_0.P0(2),FK_0.P0(3),scale*FK_0.x6(1),scale*FK_0.x6(2),scale*FK_0.x6(3),'r');
% End-effector Y axis - green
quiver3(FK_0.P0(1),FK_0.P0(2),FK_0.P0(3),scale*FK_0.y6(1),scale*FK_0.y6(2),scale*FK_0.y6(3),'g');
% End-effector Z axis - blue
quiver3(FK_0.P0(1),FK_0.P0(2),FK_0.P0(3),scale*FK_0.z6(1),scale*FK_0.z6(2),scale*FK_0.z6(3),'b');

%% Camera offset visualization
% Offset segment from flange origin (P0) to the camera
plot3([FK_0.P0(1) FK_0.cam_pos(1)], [FK_0.P0(2) FK_0.cam_pos(2)],[FK_0.P0(3) FK_0.cam_pos(3)], 'm-');

plot3(FK_0.P0(1),FK_0.P0(2),FK_0.P0(3),'ks','MarkerFaceColor','w');
plot3(FK_0.cam_pos(1),FK_0.cam_pos(2),FK_0.cam_pos(3),'ro','MarkerFaceColor','r');
text(FK_0.cam_pos(1)+offset,FK_0.cam_pos(2),FK_0.cam_pos(3)-offset,'camera','Color','r');
quiver3(FK_0.cam_pos(1),FK_0.cam_pos(2),FK_0.cam_pos(3), scale*FK_0.cam_dir(1),scale*FK_0.cam_dir(2),scale*FK_0.cam_dir(3),'r');


% Configure the axes
axis equal % Important! Scales all three axis the same so the robot isn't squished and stretched
grid on % Draw a light grid in the background of the figure axes
xlabel('X_0 (m)')
ylabel('Y_0 (m)')
zlabel('Z_0 (m)')