function run_dubins_cases(folder)
% Exercise both GUI feedback modes and log the complete ship-relative handover.
repo=fileparts(fileparts(fileparts(mfilename('fullpath'))));mdl='Close_Loop_transition';
load_system(fullfile(repo,'matlab','model','inner_loop','simu',[mdl '.slx']));
cleanup=onCleanup(@()close_system(mdl,0));
set_param(mdl,'StartFcn','','StopFcn',''); ws=get_param(mdl,'ModelWorkspace');
% These two legacy controllers feed only the unused input of the selector.
% Skip their H-infinity synthesis in batch runs of the Dubins servo.
uw=[mdl '/HELI_CONT_V_NED/UWV_CONT'];
assert(strcmp(get_param([uw '/Select Dubins servo'],'sw'),'1'));
for name={'H_inf_u,w,v,psi','LPV_H_inf_u,w,v,psi'}
    set_param([uw '/' name{1}],'Commented','on');
end
modes=["formal","ideal"];
summary=table();
for k=1:3
    path=fullfile(folder,sprintf('case_%02d',k));mkdir(path);
    set_param([mdl '/Flight plan'],'Sortie',num2str(k));
    for mode=modes
        set_param([mdl '/Manual Switch'],'sw',num2str(mode=="ideal"));
        out=sim(mdl);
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
            assert(max(abs(plantKnots*1852/3600-tr{:,5:7}),[],'all')<1e-7);
        else
            assert(max(abs(tr{:,5:7}-tr{:,8:10}),[],'all')<1e-7);
        end
        row=summarize(k,mode,tr,plan,T,vs,trim);
        summary=[summary;row]; %#ok<AGROW>
        writetable(summary,fullfile(folder,'summary.csv'));
        disp(row);
    end
    plotSortie(path,k,plan,vs,offset,after);
end
checkActions(folder,mdl,ws);
assert(all(summary.finished),'A sortie timed out before stable co-motion; see summary.csv.');
end

function tr=logFlight(out,plan,vs,offset,after,trim)
[r,t]=samples(out,'position_NED_m');
v=samples(out,'velocity_feedback_mps'); cmd=samples(out,'velocity_command_mps');
action=samples(out,'dubins_action'); reached=samples(out,'endpoint_reached');
refs=samples(out,'phase_reference_m'); phase=samples(out,'transition_state');
x=samples(out,'after_plant_state'); gain=samples(out,'velocity_port_gain');
native=samples(out,'native_velocity_command_kn');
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
assert(all(isfinite(tr{:,:}),'all') && max(abs(diff(t)-0.02))<1e-8);
assert(max(abs(vecnorm(cmd(phase(:,1)==0,:),2,2)-plan(7)))<1e-8);
assert(max(abs(native.*gain-cmd*3600/1852),[],'all')<1e-7);
assert(all(diff(gain)<=1e-10) && all(gain>=1) && all(gain(phase(:,1)==2)==1));
assert(all(ismember(diff(phase(:,1)),[0 1])));
end

function row=summarize(k,mode,tr,plan,T,vs,trim)
captured=any(tr.stage>=1); finished=logical(tr.reached(end));
capture=NaN; pursuit=NaN; gap=NaN; sternError=NaN; captureCourse=NaN; dwell=NaN;
if captured
    capture=tr.capture_s(end);
    [~,idx]=min(abs(tr.time_s-capture)); sternError=tr.target_error_m(idx);
    captureCourse=tr.course_error_deg(idx);
    brake=tr(tr.stage==1,:);
    gainFraction=(brake.port_gain-1)/(3.333-1);
    brakeSpeed=vecnorm(brake{:,8:10},2,2);
    assert(max(abs(brakeSpeed-(vs+(plan(7)-vs)*gainFraction)))<1e-8);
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
    assert(all(abs(mod(tail.yaw_deg+180,360)-180)<=2) && all(abs(tail{:,{'p_deg_s','q_deg_s','r_deg_s'}})<=1,'all'));
end
belowSea=NaN;
first=find(tr.down_m>0,1);
if ~isempty(first), belowSea=tr.time_s(first); end
level=tr.time_s>=plan(6) & tr.stage==0;
row=table(k,mode,T,sum(plan(12:14)),captured,capture,sternError,pursuit,gap,...
    finished,tr.time_s(end),tr.south_of_ship_m(end),-tr.down_m(end),tr.speed_kt(end),...
    tr.after_error_m(end),tr.ship_relative_speed_mps(end),tr.course_error_deg(end),...
    tr.roll_deg(end),tr.pitch_deg(end),tr.yaw_deg(end),dwell,captureCourse,belowSea,...
    max(abs(tr.altitude_error_m(level))),max(abs(tr.speed_kt(level)-plan(7)*3600/1852)),...
    'VariableNames',{'sortie','mode','planned_s','dubins_length_m','captured','capture_s',...
    'stern_point_error_m','pursuit_s','south_at_pursuit_m','finished','end_s','final_south_m',...
    'final_height_m','final_speed_kt','after_error_m','ship_relative_speed_mps','north_course_error_deg',...
    'roll_deg','pitch_deg','yaw_deg','stable_hold_s','capture_course_error_deg','first_below_sea_s',...
    'max_level_height_error_m','max_level_speed_error_kt'});
end

function [data,t]=samples(out,name)
ts=out.logsout.getElement(name).Values;t=ts.Time(:);
if ts.IsTimeFirst, data=reshape(ts.Data,numel(t),[]);else,data=reshape(ts.Data,[],numel(t)).';end
end

function plotSortie(path,k,plan,vs,offset,after)
a=readtable(fullfile(path,'ideal.csv')); b=readtable(fullfile(path,'formal.csv'));
f=figure('Visible','off','Color','w','Position',[0 0 1050 690]);cleanup=onCleanup(@()close(f));
tl=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(tl);hold(ax,'on');grid(ax,'on');axis(ax,'equal');
route=a.stage==0;
plot(ax,a.ref_e_m(route),a.ref_n_m(route),'k-','LineWidth',2.5);
plot(ax,a.east_m,a.north_m,'-','Color',[0 .52 .70],'LineWidth',1.8);
plot(ax,b.east_m,b.north_m,'--','Color',[.80 .25 .10],'LineWidth',1.4);
plot(ax,0,vs*b.time_s(end)-after(1),'kp','MarkerFaceColor','y','MarkerSize',9);
xlabel(ax,'East (m)');ylabel(ax,'North (m)');
legend(ax,{'Dubins plan','Ideal','Helicopter','AfterTransition at helicopter stop'},'Location','best');
for panel=2:4
    ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
    if panel==2
        % Zoom the ship-relative geometry from the first stern capture.
        ta=a(a.stage>0,:);tb=b(b.stage>0,:);
        plot(ax,ta.time_s,ta.south_of_ship_m,'Color',[0 .52 .70],'LineWidth',1.8);
        plot(ax,tb.time_s,tb.south_of_ship_m,'--','Color',[.80 .25 .10],'LineWidth',1.4);
        yline(ax,offset,':','Dubins');yline(ax,after(1),':','AfterTransition');
        ylabel(ax,'Distance south of ship (m)');
    else
        if panel==3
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
set_param([mdl '/Flight plan'],'Sortie','1');transition_init(mdl);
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
