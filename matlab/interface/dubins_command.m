function [command,action] = dubins_command(plan,position,time,shipSpeed,offset)
% Closed-loop NED velocity command in m/s. Feedback position is integrated
% from the selected velocity port. Use half-sample tangent for zero-order hold.
[reference,~,~,action] = dubins_reference(plan,time);
[~,feedforward] = dubins_reference(plan,time+0.01);
speed = plan(7);
arrival = plan(6)+sum(plan(12:14))/speed;
if time>arrival
    reference(1) = shipSpeed*time-offset;
end
error = reference-position(:);
direction = feedforward + 0.22*error;
if norm(direction)<1e-8
    direction = feedforward;
end
command = speed*direction/norm(direction);
if time==0
    [~,command] = dubins_reference(plan,0);
end
end
