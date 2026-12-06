function run_dubins_cases(folder,entryAttitude)
% Exercise both GUI feedback modes and log the complete ship-relative handover.
repo=fileparts(fileparts(fileparts(mfilename('fullpath'))));mdl='Close_Loop_transition';
load_system(fullfile(repo,'matlab','model','inner_loop','simu',[mdl '.slx']));
cleanup=onCleanup(@()close_system(mdl,0));
set_param(mdl,'StartFcn','','StopFcn',''); ws=get_param(mdl,'ModelWorkspace');
% Verify that the imported fixed H-infinity branch supplies the feedback term.
uw=[mdl '/HELI_CONT_V_NED/UWV_CONT'];
assert(strcmp(get_param([uw '/Manual Switch'],'sw'),'0') && ...
    strcmp(get_param([uw '/H_inf_u,w,v,psi/MATLAB System'],'System'),'H_inf'));
set_param([uw '/LPV_H_inf_u,w,v,psi'],'Commented','on');
if nargin>=2 && strlength(entryAttitude)>0
    set_param([mdl '/Flight plan'],'EntryAttitude',entryAttitude);
end
entryAttitude=get_param([mdl '/Flight plan'],'EntryAttitude');
modes=["formal","ideal"];
summary=table();
for k=1:3
    path=fullfile(folder,sprintf('case_%02d',k));mkdir(path);
    set_param([mdl '/Flight plan'],'Sortie',num2str(k));
    for mode=modes
        set_param([mdl '/Manual Switch'],'sw',num2str(mode=="ideal"));
        [out,solverMessage]=simulateSortie(mdl);
        if strlength(solverMessage)>0, writelines(solverMessage,fullfile(path,mode+"_solver.txt")); end
        plan=getVariable(ws,'dubinsPlan'); T=getVariable(ws,'dubinsArrival');
        vs=getVariable(ws,'dubinsShipSpeed');offset=getVariable(ws,'dubinsOffset');
        after=getVariable(ws,'afterTarget'); trim=getVariable(ws,'euler_0');
        tr=logFlight(out,plan,vs,offset,after,trim);
        writetable(tr,fullfile(path,mode+".csv"));
        writematrix(plan,fullfile(path,'plan.csv'));
        expected=getVariable(ws,'initialVelocity');
        assert(norm(tr{1,2:4}.'-plan(1:3))<1e-7 && norm(tr{1,5:7}.'-expected)<1e-5);
        if mode=="formal"
            plantKnots=samples(out,'velocity_feedback_kn');
            assert(all(abs(plantKnots*(1852/3600)-tr{:,5:7})<=1e-10*(1+abs(tr{:,5:7})),'all'));
        else
            assert(max(abs(tr{:,5:7}-tr{:,8:10}),[],'all')<1e-7);
        end
        row=summarize(k,mode,tr,plan,T,vs,trim);
        row.entry_attitude=string(entryAttitude);
        row.entry_yaw_deg=tr.yaw_deg(1);
        row.entry_course_deg=atan2d(tr.ve_mps(1),tr.vn_mps(1));
        row.entry_yaw_error_deg=mod(row.entry_yaw_deg-row.entry_course_deg+180,360)-180;
        if strcmp(entryAttitude,'Course aligned')
            assert(abs(row.entry_yaw_error_deg)<1e-8,'Measured entry yaw and course differ.');
        end
        row.solver_failed=strlength(solverMessage)>0;
        if row.solver_failed
            row{1,{'roll_deg','pitch_deg','yaw_deg'}}=nan(1,3);
        end
        if isfinite(row.first_below_sea_s), row.status="sea_crossing";
        elseif row.solver_failed, row.status="solver_failed";
        elseif row.finished, row.status="stable_follow";
        elseif row.captured, row.status="follow_timeout";
        else, row.status="capture_timeout";
        end
        summary=[summary;row]; %#ok<AGROW>
        writetable(summary,fullfile(folder,'summary.csv'));
        disp(row);
    end
    plotSortie(path,k,plan,vs,offset,after);
end
checkActions(folder,mdl,ws);
assert(all(summary.finished),'At least one sortie failed the stable-follow test; see status in summary.csv.');
end

function [out,message]=simulateSortie(mdl)
out=sim(mdl,'CaptureErrors','on');message=string(out.ErrorMessage);
if strlength(message)==0, return; end
% Simulink can stop the shadow plant in ideal mode when its derivative
% diverges. Replay up to the last finite solver step and keep the error.
% Only handle runtime integrator failures. Setup/wiring errors must surface.
stamp=regexp(message,'(?:时间|time)\s*[''"]?([0-9]+(?:\.[0-9]+)?)','tokens','once','ignorecase');
if isempty(stamp) || ~contains(message,"Integrator"), error('%s',message); end
dt=0.02;
until=dt*(floor(str2double(stamp{1})/dt)-1);
assert(until>0);
out=sim(mdl,'StopTime',num2str(until,17));
end

function tr=logFlight(out,plan,vs,offset,after,trim)
[r,t]=samples(out,'position_NED_m');
v=samples(out,'velocity_feedback_mps'); cmd=samples(out,'velocity_command_mps');
action=samples(out,'dubins_action'); reached=samples(out,'endpoint_reached');
refs=samples(out,'phase_reference_m'); phase=samples(out,'transition_state');
x=samples(out,'after_plant_state'); gain=samples(out,'port_gain');
native=samples(out,'native_reference_mps')/0.514444;
actual=samples(out,'native_feedback_kn');
feedback=samples(out,'velocity_feedback_kn');
raw=samples(out,'hinf_actuators'); selected=samples(out,'feedback_actuators');
feedforward=samples(out,'turn_trim'); applied=samples(out,'controller_actuators');
assert(isequaln(raw,selected) && isequaln(applied,raw+feedforward),...
    'Applied actuator channels must equal the selected H-infinity correction plus trim.');
assert(isequaln(actual.*gain,feedback),'Native feedback must pass once through port scaling.');
assert(max(abs(samples(out,'command_kn')-cmd*(3600/1852)),[],'all')<1e-7);
goal=dubins_reference(plan,plan(6));
sternError=vecnorm(r-[vs*t-offset,zeros(size(t)),repmat(goal(3),size(t))],2,2);
gap=vs*t-r(:,1);
afterError=vecnorm([gap-after(1),r(:,2),r(:,3)+after(2)],2,2);
relativeSpeed=vecnorm(v-[vs 0 0],2,2);
angles=rad2deg(x(:,[8 4 9])+trim(:).');
rates=rad2deg(x(:,[6 3 7]));
tr=array2table([t r v cmd refs action double(reached) vecnorm(v,2,2)*3600/1852 ...
    refs(:,3)-r(:,3) sternError atan2d(v(:,2),v(:,1)) phase(:,1) gain native ...
    gap afterError relativeSpeed angles rates phase(:,[2 8 9 10])],...
    'VariableNames',{'time_s','north_m','east_m','down_m','vn_mps','ve_mps','vd_mps',...
    'cmd_n_mps','cmd_e_mps','cmd_d_mps','ref_n_m','ref_e_m','ref_d_m','action','reached',...
    'speed_kt','altitude_error_m','target_error_m','course_error_deg','stage','port_gain',...
    'native_cmd_n_kt','native_cmd_e_kt','native_cmd_d_kt','south_of_ship_m','after_error_m',...
    'ship_relative_speed_mps','roll_deg','pitch_deg','yaw_deg','p_deg_s','q_deg_s','r_deg_s',...
    'capture_s','filter_tau_s','pursuit_s','stable_since_s'});
% The raw trajectory can overflow after a sea crossing / derivative failure.
% Validate usable flight data before reporting the physical failure.
first=find(r(:,3)>=0,1); if isempty(first), first=numel(t); end
assert(all(isfinite(tr{1:first,:}),'all') && max(abs(diff(t)-0.02))<1e-8);
assert(max(abs(vecnorm(cmd(phase(:,1)==0 & t<=t(first),:),2,2)-plan(7)))<1e-8);
assert(all(gain>=1) && max(gain)<=max(1,plan(7)*3600/1852/30)+1e-8);
assert(all(ismember(diff(phase(:,1)),[0 1])));
end

function row=summarize(k,mode,tr,plan,T,vs,trim)
captured=any(tr.stage>=1); finished=logical(tr.reached(end)) && all(tr.down_m<0);
capture=NaN; pursuit=NaN; gap=NaN; sternError=NaN; captureCourse=NaN; dwell=NaN;
if captured
    capture=tr.capture_s(end);
    [~,idx]=min(abs(tr.time_s-capture)); sternError=tr.target_error_m(idx);
    captureCourse=tr.course_error_deg(idx);
    brake=tr(tr.stage==1,:);
    brakeSpeed=vecnorm(brake{:,8:10},2,2);
    assert(all(diff(brakeSpeed)<=1e-8) && all(brakeSpeed>=vs-1e-8));
end
if any(tr.stage==2)
    pursuit=tr.pursuit_s(end);
    [~,idx]=min(abs(tr.time_s-pursuit)); gap=tr.south_of_ship_m(idx);
    assert(norm(tr{idx,5:7}-vs*[cosd(captureCourse) sind(captureCourse) 0])<=0.25+1e-9);
end
if finished
    dwell=tr.time_s(end)-tr.stable_since_s(end);
    tail=tr(tr.time_s>=tr.stable_since_s(end)-1e-9,:);
    assert(dwell>=3-1e-9 && all(tail.stage==2) && all(tail.after_error_m<=1+1e-9));
    assert(all(tail.ship_relative_speed_mps<=0.2+1e-9) && (vs==0 || all(abs(tail.course_error_deg)<=1)));
    assert(all(abs(tail.roll_deg-rad2deg(trim(1)))<=2) && all(abs(tail.pitch_deg-rad2deg(trim(2)))<=2));
    assert(all(abs(mod(tail.yaw_deg+180,360)-180)<=2) && all(abs(tail{:,{'p_deg_s','q_deg_s','r_deg_s'}})<=5,'all'));
end
belowSea=NaN;
first=find(tr.down_m>0,1);
if ~isempty(first), belowSea=tr.time_s(first); end
level=tr.time_s>=plan(6) & tr.stage==0;
if isfinite(belowSea), level=level & tr.time_s<belowSea; end
if any(level)
    heightError=max(abs(tr.altitude_error_m(level)));
    speedError=max(abs(tr.speed_kt(level)-plan(7)*3600/1852));
else
    heightError=NaN; speedError=NaN;
end
row=table(k,mode,T,sum(plan(12:14)),captured,capture,sternError,pursuit,gap,...
    finished,tr.time_s(end),tr.south_of_ship_m(end),-tr.down_m(end),tr.speed_kt(end),...
    tr.after_error_m(end),tr.ship_relative_speed_mps(end),tr.course_error_deg(end),...
    tr.roll_deg(end),tr.pitch_deg(end),tr.yaw_deg(end),dwell,captureCourse,belowSea,...
    heightError,speedError,...
    'VariableNames',{'sortie','mode','planned_s','dubins_length_m','captured','capture_s',...
    'stern_point_error_m','pursuit_s','south_at_pursuit_m','finished','end_s','final_south_m',...
    'final_height_m','final_speed_kt','after_error_m','ship_relative_speed_mps','north_course_error_deg',...
    'roll_deg','pitch_deg','yaw_deg','stable_hold_s','capture_course_error_deg','first_below_sea_s',...
    'max_level_height_error_m','max_level_speed_error_kt'});
if isfinite(belowSea)
    % A solver endpoint after a sea crossing is not a flight measurement.
    terminal={'final_south_m','final_height_m','final_speed_kt','after_error_m',...
        'ship_relative_speed_mps','north_course_error_deg','roll_deg','pitch_deg','yaw_deg'};
    row{1,terminal}=nan(1,numel(terminal));
end
end

function [data,t]=samples(out,name)
ts=out.logsout.getElement(name).Values;t=ts.Time(:);
if ts.IsTimeFirst, data=reshape(ts.Data,numel(t),[]);else,data=reshape(ts.Data,[],numel(t)).';end
end

function plotSortie(path,k,plan,vs,offset,after)
a=readtable(fullfile(path,'ideal.csv')); b=readtable(fullfile(path,'formal.csv'));
crossing=find(b.down_m>=0,1);
if ~isempty(crossing) && crossing>1
    % End the displayed flight at sea level between the two solver samples.
    b=b(1:crossing,:);
    w=-b.down_m(end-1)/(b.down_m(end)-b.down_m(end-1));
    cols={'time_s','east_m','north_m','down_m','target_error_m','south_of_ship_m','speed_kt'};
    b{end,cols}=b{end-1,cols}+w*(b{end,cols}-b{end-1,cols});
    b.down_m(end)=0;
end
f=figure('Visible','off','Color','w','Position',[0 0 1050 690]);cleanup=onCleanup(@()close(f));
tl=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(tl);hold(ax,'on');grid(ax,'on');axis(ax,'equal');
route=a.stage==0;
plot(ax,a.ref_e_m(route),a.ref_n_m(route),'k-','LineWidth',2.5);
plot(ax,a.east_m,a.north_m,'-','Color',[0 .52 .70],'LineWidth',1.8);
plot(ax,b.east_m,b.north_m,'--','Color',[.80 .25 .10],'LineWidth',1.4);
plot(ax,0,vs*b.time_s(end)-after(1),'kp','MarkerFaceColor','y','MarkerSize',9);
xlabel(ax,'East (m)');ylabel(ax,'North (m)');
legend(ax,{'Dubins plan','Ideal','H-infinity (airborne)','AfterTransition at last flight sample'},'Location','best');
for panel=2:4
    ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
    if panel==2 && any(b.stage>0)
        % Zoom the ship-relative geometry from the first stern capture.
        ta=a(a.stage>0,:);tb=b(b.stage>0,:);
        plot(ax,ta.time_s,ta.south_of_ship_m,'Color',[0 .52 .70],'LineWidth',1.8);
        plot(ax,tb.time_s,tb.south_of_ship_m,'--','Color',[.80 .25 .10],'LineWidth',1.4);
        yline(ax,offset,':','Dubins');yline(ax,after(1),':','AfterTransition');
        ylabel(ax,'Distance south of ship (m)');
    else
        if panel==2
            ya=a.target_error_m;yb=b.target_error_m;target=2;label='Distance to moving stern target (m)';
        elseif panel==3
            ya=-a.down_m;yb=-b.down_m;target=after(2);label='Height above sea (m)';
        else
            ya=a.speed_kt;yb=b.speed_kt;target=vs*3600/1852;label='Ground speed (kt)';
        end
        plot(ax,a.time_s,ya,'Color',[0 .52 .70],'LineWidth',1.8);
        plot(ax,b.time_s,yb,'--','Color',[.80 .25 .10],'LineWidth',1.4);
        yline(ax,target,':');ylabel(ax,label);
    end
    if any(b.stage>=1), xline(ax,b.capture_s(end),':','Brake'); end
    if any(b.stage==2), xline(ax,b.pursuit_s(end),':','Pursuit'); end
    xlabel(ax,'Time (s)');
end
title(tl,sprintf('Sortie %d  |  Dubins radius %.0f m  |  AfterTransition %.0f m south, %.0f m high',k,plan(8),after(1),after(2)));
exportgraphics(f,fullfile(path,'comparison.png'),'Resolution',150);
end

function checkActions(folder,mdl,ws)
set_param([mdl '/Flight plan'],'Sortie','1','EntryAttitude','Course aligned');transition_init(mdl);
set_param([mdl '/Manual Switch'],'sw','0');
base=getVariable(ws,'dubinsPlan'); block=[mdl '/Flight plan/Dubins primitives'];
results=table();
for sign=[-1 1 0]
    p=base; T=2*pi*p(8)/p(7); if sign==0,T=30;end
    p(9:11)=[sign;0;0];p(12:14)=[T*p(7);0;0];
    set_param(block,'Value',mat2str(p,17)); duration=floor(T/0.02)*0.02;
    out=sim(mdl,'StopTime',num2str(duration,17));
    tr=logFlight(out,p,getVariable(ws,'dubinsShipSpeed'),getVariable(ws,'dubinsOffset'),...
        getVariable(ws,'afterTarget'),getVariable(ws,'euler_0'));
    delta=[tr.north_m-p(1),tr.east_m-p(2)]; right=[-sin(p(4));cos(p(4))];
    if sign~=0
        radius=vecnorm(delta-sign*p(8)*right.',2,2); pathError=radius-p(8);
        meanRadius=mean(radius);
    else
        pathError=delta*right;meanRadius=NaN;
    end
    course=unwrap(atan2(tr.ve_mps,tr.vn_mps)); turn=rad2deg(course(end)-course(1));
    maxError=max(abs(pathError));speedError=max(abs(tr.speed_kt-p(7)*3600/1852));
    heightError=max(abs(tr.altitude_error_m));
    ok=abs(turn-sign*duration*p(7)/p(8)*180/pi)<2 && maxError<2 && speedError<1 && heightError<1;
    row=table(sign,duration,turn,meanRadius,maxError,speedError,heightError,ok,...
        'VariableNames',{'turn_sign','time_s','actual_course_change_deg','mean_radius_m','max_path_error_m','max_speed_error_kt','max_height_error_m','passed'});
    results=[results;row]; %#ok<AGROW>
    writetable(tr,fullfile(folder,sprintf('action_%+d.csv',sign)));
    writetable(results,fullfile(folder,'actions.csv'));disp(row);
end
assert(all(results.passed),'An inner-loop primitive exceeded its test tolerance; see actions.csv.');
end
