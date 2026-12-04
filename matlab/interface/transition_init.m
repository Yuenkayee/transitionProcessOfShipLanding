function transition_init(mdl)
ws=get_param(mdl,'ModelWorkspace');
mask=[mdl '/Flight plan'];
sortie=str2double(get_param(mask,'Sortie'));
kn=1852/3600;
speed=str2double(get_param(mask,'v_heli'))*kn;
shipSpeed=str2double(get_param(mask,'v_ship'))*kn;
radius=str2double(get_param(mask,'r_dubins'));
offset=str2double(get_param(mask,'d_dubins'));
afterOffset=str2double(get_param(mask,'d_afterTransition'));
afterHeight=str2double(get_param(mask,'h_afterTransition'));
validateattributes(afterOffset,{'double'},{'scalar','finite','positive','<',offset});
validateattributes(afterHeight,{'double'},{'scalar','finite','positive'});
assignin(ws,'afterTarget',[afterOffset;afterHeight]);
validateattributes(speed,{'double'},{'scalar','finite','positive'});
% Reconstruct the original three first-leg velocities, including down speed.
cases=[-20 50;8 75;24 100];
bearing=deg2rad(cases(sortie,1)); h=cases(sortie,2);
start=[sqrt(1852^2-h^2)*[cos(bearing);sin(bearing)];-h];
oldTarget=[-500;0;-50]-start;
v0=100*kn; vs0=30*kn;
q=vs0*oldTarget(1);
t=dot(oldTarget,oldTarget)/(sqrt(q*q+(v0^2-vs0^2)*dot(oldTarget,oldTarget))-q);
leg=oldTarget+[vs0*t;0;0];
velocity=speed*leg/norm(leg);
position=start+[0;12;-3];
[plan,arrival]=dubins_plan(position,velocity,shipSpeed,offset,radius);
transitions=plan(6)+[0;cumsum(plan(12:14))]/speed;
times=unique([0;transitions;linspace(0,arrival,max(2,ceil(arrival*speed/12)))']);
curve=zeros(3,numel(times));
for i=1:numel(times), curve(:,i)=dubins_reference(plan,times(i)); end
[~,junctions]=ismember(unique([0;transitions]),times);
inner=fileparts(fileparts(get_param(mdl,'FileName')));
p=load(fullfile(inner,'datas','landingParam.mat'));
for name=fieldnames(p).', assignin(ws,name{1},p.(name{1})); end
assignin(ws,'dubinsPlan',plan);
assignin(ws,'dubinsArrival',arrival); assignin(ws,'dubinsTimeout',ceil(arrival+30));
assignin(ws,'dubinsShipSpeed',shipSpeed); assignin(ws,'dubinsOffset',offset);
assignin(ws,'plannedNED',curve(:,junctions)); assignin(ws,'referenceNED',curve);
assignin(ws,'initialPosition',position); assignin(ws,'initialVelocity',velocity);
assignin(ws,'commandPeriod',0.02);
% Initialize the actual nine-state LPV plant and its trim feedforward.
[gains,initialState] = dubins_servo_design(p,velocity);
assignin(ws,'dubinsServo',gains); assignin(ws,'initialPerturbation',initialState);
end
