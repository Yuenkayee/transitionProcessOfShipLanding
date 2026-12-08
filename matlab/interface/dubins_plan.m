function [plan,arrival] = dubins_plan(position,velocity,shipSpeed,distance,radius,onlyCSC,minFinalTurnTime)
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
if nargin<7, minFinalTurnTime=0; end
validateattributes(minFinalTurnTime,{'double'},{'scalar','real','finite','nonnegative'});
if nargin>=6 && onlyCSC
    connection.DisabledPathTypes={'LRL','RLR'};
end
goal = @(t) [0,shipSpeed*(entry+t)-distance,pi/2];
if minFinalTurnTime>0
    [best,lengths] = final_turn_intercept(connection,startPose,goal,speed,shipSpeed,radius,minFinalTurnTime);
else
    best = original_intercept(connection,startPose,goal,speed,shipSpeed);
    lengths = best.MotionLengths;
end
plan(9:11) = double(strcmp(best.MotionTypes,'R'))-double(strcmp(best.MotionTypes,'L'));
plan(12:14) = lengths;
arrival = entry+sum(lengths)/speed;
[endPos,~,endCourse] = dubins_reference(plan,arrival);
assert(norm(endPos(1:2)-[shipSpeed*arrival-distance;0])<1e-5 && ...
    abs(atan2(sin(endCourse),cos(endCourse)))<1e-8,'Dubins terminal pose mismatch.');
end

function best = original_intercept(connection,startPose,goal,speed,shipSpeed)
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
end

function [best,lengths] = final_turn_intercept(connection,startPose,goal,speed,shipSpeed,radius,minTime)
% An already admissible unconstrained optimum remains optimal. A jump in the
% minimum-length envelope need not rule out a rendezvous on a different family.
try
    best = original_intercept(connection,startPose,goal,speed,shipSpeed);
    lengths = best.MotionLengths;
    if lengths(3)/speed>minTime, return; end
catch err
    if ~strcmp(err.identifier,'dubins:InterceptGap'), rethrow(err); end
end

% Keep the three-primitive representation. A full revolution on the last
% circle preserves its endpoint and heading, even for a collinear arrival.
% Recompute the target for the later arrival, not for the old intercept.
circumference = 2*pi*radius;
% If a whole number of revolutions exactly meets the limit, another is needed.
maxLoops = floor(minTime*speed/circumference)+1;
initialGoal = goal(0);
separation = norm(startPose(1:2)-initialGoal(1:2));
% CSC straight length <= separation + shipSpeed*t + 2*r; its two
% turns total <= 4*pi*r. Three circular arcs total <= 6*pi*r.
horizon = (separation+2*radius+(3+maxLoops)*circumference)/(speed-shipSpeed);
n = min(512,max(64,ceil(8*horizon*shipSpeed/radius)));
times = linspace(0,horizon,n+1);
goals = repmat(initialGoal,numel(times),1);
goals(:,2) = initialGoal(2)+shipSpeed*times(:);
[~,costs] = connect(connection,startPose,goals,'PathSegments','all');
residual = costs-speed*times;
bestTime = inf;
for loops=0:maxLoops
    extra = loops*circumference;
    for family=1:size(costs,1)
        f = residual(family,:)+extra;
        brackets = find((f(1:end-1)>=0 & f(2:end)<=0) | (f(1:end-1)<=0 & f(2:end)>=0));
        for i=brackets
            if times(i)>=bestTime, break; end
            lo=times(i); hi=times(i+1); flo=f(i);
            while true
                t=(lo+hi)/2;
                [paths,lens]=connect(connection,startPose,goal(t),'PathSegments','all');
                delta=lens(family)+extra-speed*t;
                if ~isfinite(delta), break; end
                if abs(delta)<1e-8
                    candidate=paths{family};
                    segments=candidate.MotionLengths;
                    segments(3)=segments(3)+extra;
                    if ~strcmp(candidate.MotionTypes{3},'S') && segments(3)/speed>minTime && t<bestTime
                        best=candidate; lengths=segments; bestTime=t;
                    end
                    break
                end
                % Reject a discontinuous sign change unless its residual vanishes.
                if t==lo || t==hi, break; end
                if (flo>=0)==(delta>=0), lo=t; flo=delta; else, hi=t; end
            end
        end
    end
end
assert(isfinite(bestTime),'dubins:InterceptGap','No certified intercept meets the final-turn duration.');
end
