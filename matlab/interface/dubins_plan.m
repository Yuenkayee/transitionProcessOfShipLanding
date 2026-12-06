function [plan,arrival] = dubins_plan(position,velocity,shipSpeed,distance,radius,onlyCSC)
% NED metres, m/s. Ship starts at the origin and steams north from t=0.
validateattributes(position,{'double'},{'column','numel',3,'finite'});
validateattributes(velocity,{'double'},{'column','numel',3,'finite'});
speed = norm(velocity);
validateattributes(shipSpeed,{'double'},{'scalar','finite','nonnegative','<',speed});
validateattributes(distance,{'double'},{'scalar','finite','positive'});
validateattributes(radius,{'double'},{'scalar','finite','positive'});
assert(hypot(velocity(1),velocity(2))>0,'The entry velocity must define a horizontal course.');
course = atan2(velocity(2),velocity(1));
gamma = atan2(velocity(3),hypot(velocity(1),velocity(2)));
entry = 2*double(abs(gamma)>1e-12);
% [initial NED; course; flight path angle (down positive); entry time;
%  speed; radius; three signed turn directions; three segment lengths].
plan = [position;course;gamma;entry;speed;radius;zeros(6,1)];
start = dubins_reference(plan,entry);
% Navigation Toolbox uses Cartesian x/y and counterclockwise headings.
% Use east/north for x/y, so the toolbox's L and R are physical left/right.
startPose = [start(2) start(1) pi/2-course];
connection = dubinsConnection('MinTurningRadius',radius);
if nargin>=6 && onlyCSC
    connection.DisabledPathTypes={'LRL','RLR'};
end
goal = @(t) [0,shipSpeed*(entry+t)-distance,pi/2];
% D(t2) <= D(t1) + shipSpeed*(t2-t1): append a straight northbound leg.
% Thus D(t)-speed*t decreases. Bracket the first possible arrival.
[~,length0] = connect(connection,startPose,goal(0));
lo = 0;
hi = length0/(speed-shipSpeed);
while (hi-lo)*speed>1e-7
    mid = lo+(hi-lo)/2;
    if mid==lo || mid==hi, break; end
    [~,len] = connect(connection,startPose,goal(mid));
    if len>speed*mid, lo=mid; else, hi=mid; end
end
[paths,len] = connect(connection,startPose,goal(hi));
assert(abs(len-speed*hi)<1e-5,'dubins:InterceptGap',...
    'Shortest-path length jumps at this intercept. No continuous-root solution certified.');
best = paths{1};
plan(9:11) = double(strcmp(best.MotionTypes,'R'))-double(strcmp(best.MotionTypes,'L'));
plan(12:14) = best.MotionLengths;
arrival = entry+len/speed;
[endPos,~,endCourse] = dubins_reference(plan,arrival);
assert(norm(endPos(1:2)-[shipSpeed*arrival-distance;0])<1e-5 && ...
    abs(atan2(sin(endCourse),cos(endCourse)))<1e-8,'Dubins terminal pose mismatch.');
end
