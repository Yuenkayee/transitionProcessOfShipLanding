function [next,stop,finished] = after_transition_phase(plan,position,velocity,t,x,phase,shipSpeed,sternOffset,after,trimEuler)
% All positions and velocities are NED SI; state angles and rates are radians.
next=phase;
arrival=plan(6)+sum(plan(12:14))/plan(7);
finished=false;
if phase(1)==0
    height=dubins_reference(plan,plan(6));
    target=[shipSpeed*t-sternOffset;0;height(3)];
    course=atan2(velocity(2),velocity(1));
    if t>=arrival && norm(position(:)-target)<=2 && abs(course)<=deg2rad(2) && abs(velocity(3))<0.70
        speed=norm(velocity);
        gap=shipSpeed*t-position(1)-after(1);
        % Two equal poles consume about 2*tau*(Ventry-Vship) of the gap.
        tau=min(3,max(0.1,0.70*gap/(2*max(speed-shipSpeed,eps))));
        next=[1;t;course;position(:);speed;tau;0;-1];
    end
    stop=t>=arrival+30 && next(1)==0;
    return
end
if phase(1)==1
    along=[cos(phase(3));sin(phase(3));0];
    if t-phase(2)>=10*phase(8) && norm(velocity(:)-shipSpeed*along)<=0.25
        next(1)=2;
        next(9)=t;
    end
else
    target=[shipSpeed*t-after(1);0;-after(2)];
    euler=trimEuler(:)+x([8;4;9]);
    yaw=atan2(sin(euler(3)),cos(euler(3)));
    course=atan2(velocity(2),velocity(1));
    aligned=shipSpeed==0 || abs(course)<=deg2rad(1);
    settled=norm(position(:)-target)<=1 && norm(velocity(:)-[shipSpeed;0;0])<=0.20 ...
        && aligned && abs(yaw)<=deg2rad(2) && all(abs(x([8;4]))<=deg2rad(2)) ...
        && all(abs(x([6;3;7]))<=deg2rad(5));
    if settled
        if phase(10)<0, next(10)=t; end
        finished=t-next(10)>=3-1e-9;
    else
        next(10)=-1;
    end
end
% Bound failed flights, allowing extra time for long offsets/descents.
budget=90+abs(phase(6)+after(2))/1.5+abs(sternOffset-after(1))/3;
stop=finished || t>=phase(2)+budget;
end
