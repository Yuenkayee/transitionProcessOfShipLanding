function delta=dubins_velocity_servo(knots,x,table,V_0,euler_0)
% Sampled velocity servo for the original LPV plant, state and actuator ports.
persistent integral lastCourse
course=atan2(knots(2),knots(1));
if isempty(integral), integral=zeros(3,1); lastCourse=course; end
bins=size(table,2)-1;
s=mod(course+pi,2*pi)*bins/(2*pi);
k=min(floor(s)+1,bins); w=s-(k-1);
column=table(:,k)*(1-w)+table(:,k+1)*w;
% Compensate the normal-speed port's 3.333 feedback multiplier.
desired=knots(:)*(0.514444/3.333);
R=dubins_body_rotation(euler_0+x([8 4 9]));
actual=R*(V_0+x([1 5 2]));
K=reshape(column(14:61),4,12);
% First-order feedforward for motion through the level trim schedule.
step=0.02;
dCourse=course-lastCourse;
rate=atan2(sin(dCourse),cos(dCourse))/step;
xRef=column(1:9)+column(62:70)*rate;
Rtrim=dubins_body_rotation(euler_0+column([8 4 9]));
trimVelocity=Rtrim*(V_0+column([1 5 2]));
xRef([1 5 2])=xRef([1 5 2])+Rtrim.'*(desired-trimVelocity);
delta=column(10:13)+column(71:74)*rate-K*[x(:)-xRef;integral];
integral=integral+step*(actual-desired);
lastCourse=course;
end
