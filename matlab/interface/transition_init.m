function transition_init(mdl,scenario)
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
if nargin==2
    bearing=deg2rad(scenario.bearing);
    course=bearing+pi+deg2rad(scenario.offsetAngle);
    entryRange=1852;
    if isfield(scenario,'entryRange')
        entryRange=scenario.entryRange;
        validateattributes(entryRange,{'numeric'},{'scalar','real','finite','positive'});
    end
    position=[entryRange*cos(bearing);entryRange*sin(bearing);-scenario.height];
    horizontal=sqrt(speed^2-scenario.down^2);
    velocity=[horizontal*cos(course);horizontal*sin(course);scenario.down];
    assert(ismember(string(scenario.method),["A","B","C","D"]),'未知试验方法');
    onlyCSC=strcmp(scenario.method,'D');
    useFinalTurnGate=strcmp(scenario.method,'A');
else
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
    onlyCSC=false;
    useFinalTurnGate=true;
end
% The interactive model uses method A. The three controls use the original intercept solver.
minFinalTurnTime=4.0*double(useFinalTurnGate);
[plan,arrival]=dubins_plan(position,velocity,shipSpeed,offset,radius,onlyCSC,minFinalTurnTime);
transitions=plan(6)+[0;cumsum(plan(12:14))]/speed;
times=unique([0;transitions;linspace(0,arrival,max(2,ceil(arrival*speed/12)))']);
curve=zeros(3,numel(times));
for i=1:numel(times), curve(:,i)=dubins_reference(plan,times(i)); end
[~,junctions]=ismember(unique([0;transitions]),times);
repo=fileparts(fileparts(fileparts(mfilename('fullpath'))));
inner=fullfile(repo,'external','code','inner_loop');
addpath(fullfile(inner,'algorithm'),fullfile(inner,'model'));
p=load(fullfile(inner,'datas','landingParam.mat'));
for name=fieldnames(p).', assignin(ws,name{1},p.(name{1})); end
assignin(ws,'dubinsPlan',plan);
assignin(ws,'dubinsArrival',arrival); assignin(ws,'dubinsTimeout',ceil(arrival+30));
assignin(ws,'dubinsShipSpeed',shipSpeed); assignin(ws,'dubinsOffset',offset);
assignin(ws,'plannedNED',curve(:,junctions)); assignin(ws,'referenceNED',curve);
assignin(ws,'initialPosition',position); assignin(ws,'initialVelocity',velocity);
assignin(ws,'commandPeriod',0.02);
% cmdTrans normalizes the requested cruise speed to the native 30 kt trim.
% Keep the previous entry attitude and correct only the tiny port-gain change
% (3.333 versus 100/30) when reconstructing the exact measured entry speed.
assignin(ws,'turnRegulator',ned_turn_regulator(p));
cruiseKn=speed/kn;
trimKn=min(30,cruiseKn);
assignin(ws,'transitionCruiseKn',cruiseKn);
assignin(ws,'transitionTrimKn',trimKn);
% Initial sample of the external speed-scaling law, including the blend
% between unscaled follow speed and scaled cruise for intermediate settings.
ratio=cruiseKn/trimKn;
blend=min(1,max(0,(ratio-1.1)/0.4));
initialGain=1+(ratio-1)*blend^2*(3-2*blend);
native=velocity*(0.514444/kn)/initialGain;
entryAttitude=get_param(mask,'EntryAttitude');
if strcmp(entryAttitude,'Historical')
    oldNative=velocity*(0.514444/kn)/3.333;
    x0=dubins_entry_trim(p,oldNative);
    R=dubins_body_rotation(p.euler_0+x0([8 4 9]));
    x0([1 5 2])=R.'*native-p.V_0;
else
    % Solve the forward equilibrium at the data-set yaw, then rotate about D.
    % For course-aligned entry the local velocity must point along that yaw.
    localCourse=p.euler_0(3);
    if strcmp(entryAttitude,'Forward trim')
        vTrim=dubins_body_rotation(p.euler_0)*p.V_0;
        localCourse=atan2(vTrim(2),vTrim(1));
    end
    local=[hypot(native(1),native(2))*[cos(localCourse);sin(localCourse)];native(3)];
    x0=dubins_entry_trim(p,local);
    x0(9)=plan(4)-localCourse;
    if strcmp(entryAttitude,'Course aligned')
        % Remove the trim solver's residual from the initial measured velocity.
        R=dubins_body_rotation(p.euler_0+x0([8 4 9]));
        x0([1 5 2])=R.'*native-p.V_0;
    end
end
assignin(ws,'entryPlantState',x0);
