function [position,velocity,course,action] = dubins_reference(plan,time)
% Evaluate the constant-speed entry and three exact planar Dubins primitives.
position = plan(1:3); course = plan(4); gamma = plan(5); entry = plan(6);
speed = plan(7); radius = plan(8);
if entry>0
    t = min(time,entry);
    halfSweep = gamma*t/(2*entry);
    midAngle = gamma-halfSweep;
    distance = speed*t*sinRatio(halfSweep);
    position = position+distance*[cos(midAngle)*cos(course);cos(midAngle)*sin(course);sin(midAngle)];
    if time<entry
        angle = gamma-2*halfSweep;
        velocity = speed*[cos(angle)*cos(course);cos(angle)*sin(course);sin(angle)];
        action = 2;
        return
    end
end
remaining = speed*max(0,time-entry);
action = 0;
for i=1:3
    travel = min(remaining,plan(11+i));
    sweep = plan(8+i)*travel/radius;
    middle = course+sweep/2;
    position(1:2) = position(1:2)+travel*sinRatio(sweep/2)*[cos(middle);sin(middle)];
    course = course+sweep;
    if remaining<plan(11+i)
        action = plan(8+i);
        break
    end
    remaining = max(0,remaining-travel);
end
velocity = speed*[cos(course);sin(course);0];
end

function y = sinRatio(x)
if abs(x)<1e-7
    y=1-x*x/6;
else
    y=sin(x)/x;
end
end
