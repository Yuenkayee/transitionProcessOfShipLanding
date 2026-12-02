load('~/Desktop/fileForL1/dataOfTrajectoryPointTest.mat');
plot3(pos(1,:),pos(2,:),pos(3,:),'-k');
hold on;
plot3(out.states_simu(1:end-1,1),out.states_simu(1:end-1,2),out.states_simu(1:end-1,3),'r');
hold off;
grid on;
axis equal;