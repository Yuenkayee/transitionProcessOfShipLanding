function [reference,gain,native,feedforward]=ned_turn_reference(cmd,measuredKn,att,V0,euler0,cruiseKn,trimKn,M)
% Original H_inf receives [du,dw,dv,dpsi]. Its actuator correction is
% added to the four trim inputs for the requested rectilinear/turn motion.
persistent pole speed heading direction turnRate positionError previousTrim trimDerivative cruiseScale
dt=0.02;
mpsPerNativeKnot=0.514444; % same conversion as the UVWP velocity output
demand=norm(cmd);
if isempty(pole)
    cruiseScale=demand>=1.5*trimKn; pole=demand; speed=demand; heading=euler0(3)+att(3);
    direction=[cos(heading);sin(heading);0]; turnRate=0;
    positionError=zeros(3,1); trimDerivative=zeros(9,1);
end
% Two equal poles on speed. Keep the last direction when ramping to zero.
% Cruise scaling changes port units quickly; at unity the plant itself
% must track speed steps, so filter those commands more slowly.
if cruiseScale
    tau=0.14;
else
    tau=0.70;
end
z=dt/tau; a=exp(-z);
speed=demand+a*((speed-demand)+z*(pole-demand));
pole=demand+a*(pole-demand);
if demand>1e-8, direction=cmd(:)/demand; end
horizontal=hypot(direction(1),direction(2));
change=0;
if horizontal>1e-5
    bearing=atan2(direction(2),direction(1));
    change=atan2(sin(bearing-heading),cos(bearing-heading));
    change=max(-0.5*dt,min(0.5*dt,change));
end
heading=heading+change;
turnRate=turnRate+(1-exp(-dt/0.06))*(change/dt-turnRate);

% Preserve 1:1 speed near follow/trim, then smoothly normalize to trim
% speed. At and above cruise the port gain is capped at cruiseKn/trimKn.
ratio=speed/trimKn;
if ratio>=1.5
    cruiseScale=true;
elseif ratio<=1.005
    cruiseScale=false;
end
% On the way down, retain the native trim until the external command is
% within 2% of it. Both branches agree where the hysteresis changes state.
if cruiseScale
    f=min(1,max(0,(ratio-1.005)/0.015));
else
    f=min(1,max(0,(ratio-1.1)/0.4));
end
gain=1+(max(1,min(cruiseKn,speed)/trimKn)-1)*f*f*(3-2*f);
native=mpsPerNativeKnot*speed/gain*[horizontal*cos(heading);horizontal*sin(heading);direction(3)];
error=native-mpsPerNativeKnot*measuredKn(:);
% Bounded external velocity integral corrects position drift in steady turns.
positionError=min(4,max(-4,positionError+dt*error));
request=native+0.35*error+0.50*positionError;
turnFrame=ned_turn_rotation([0;0;heading-euler0(3)]);
local=turnFrame.'*request; trimVelocity=ned_turn_rotation(euler0)*V0;
trim=M*[zeros(8,1);turnRate;local-trimVelocity;0];
% Refine the local velocity at the finite roll/pitch of the turn.
for k=1:2
    v=ned_turn_rotation(euler0+trim([8;4;9]))*(V0+trim([1;5;2]));
    trim=trim+M(:,10:12)*(local-v);
end
if isempty(previousTrim), previousTrim=trim(1:9); end
derivative=(trim(1:9)-previousTrim)/dt;
previousTrim=trim(1:9);
trimDerivative=trimDerivative+(1-exp(-dt/0.06))*(derivative-trimDerivative);
trim=trim+M(:,1:9)*trimDerivative;
reference=trim([1;2;5;9])+[0;0;0;heading-euler0(3)];
feedforward=trim(10:13);
end
