function [velocity,action,portGain,reference] = after_transition_command(plan,position,t,shipSpeed,sternOffset,after,phase)
% phase = [stage; capture time; course; capture N/E/D; capture speed;
%          brake filter time constant; pursuit time; stable-since time].
if phase(1)==0
    [velocity,action]=dubins_command(plan,position,t,shipSpeed,sternOffset);
    reference=dubins_reference(plan,t);
    arrival=plan(6)+sum(plan(12:14))/plan(7);
    if t>arrival, reference(1)=shipSpeed*t-sternOffset; end
    portGain=3.333;
    return
end
along=[cos(phase(3));sin(phase(3));0];
right=[-along(2);along(1);0];
if phase(1)==1
    elapsed=t-phase(2);
    u=elapsed/phase(8);
    % Unit step residual of two cascaded first-order low-pass filters.
    % Fade the small tail to exactly zero with zero endpoint slope.
    fade=min(1,max(0,(u-8)/2));
    residual=(1+u)*exp(-u)*(1-fade^2*(3-2*fade));
    % Match the commanded Dubins speed at the handover, even when measured
    % speed has a small tracking error at capture.
    speed=shipSpeed+(plan(7)-shipSpeed)*residual;
    portGain=1+(3.333-1)*residual;
    % Along-track motion is free. Hold the line and altitude at capture.
    reference=phase(4:6)+along*dot(along,position(:)-phase(4:6));
    error=reference-position(:);
    desired=speed*along+right*(0.35*dot(right,error))+[0;0;0.35*error(3)];
    velocity=desired*(speed/max(norm(desired),eps));
    action=3;
else
    reference=[shipSpeed*t-after(1);0;-after(2)];
    error=reference-position(:);
    % uvw_Gen component-wise atan law, in m/s, about ship velocity.
    correction=(2/pi)*[3;2;1.5].*atan(error./[4;3;2]);
    elapsed=t-phase(9);
    blend=1-(1+elapsed)*exp(-elapsed); % two 1 s poles for pursuit engagement
    north=[shipSpeed;0;0];
    velocity=(1-blend)*shipSpeed*along+blend*(north+correction);
    portGain=1;
    action=4;
end
end
