function run_dubins_cases(folder)
% The GUI model supplies both actual velocity branches. All CSV units are SI.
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
        tr=logFlight(out,plan,vs,offset);
        expected=getVariable(ws,'initialVelocity');
        assert(norm(tr{1,2:4}.'-plan(1:3))<1e-7 && norm(tr{1,5:7}.'-expected)<1e-5);
        if mode=="formal"
            plantKnots=samples(out,'velocity_feedback_kn');
            assert(max(abs(plantKnots*1852/3600-tr{:,5:7}),[],'all')<1e-7);
        else
            assert(max(abs(tr{:,5:7}-tr{:,8:10}),[],'all')<1e-7);
        end
        writetable(tr,fullfile(path,mode+".csv"));
        writematrix(plan,fullfile(path,'plan.csv'));
        first=find(tr.down_m>0,1); below=NaN;
        if ~isempty(first), below=tr.time_s(first); end
        atEnd=tr.time_s>=plan(6) & tr.time_s<=T;
        row=table(k,mode,T,sum(plan(12:14)),tr.time_s(end),logical(tr.reached(end)),...
            tr.target_error_m(end),tr.course_error_deg(end),max(abs(tr.altitude_error_m(atEnd))),...
            max(abs(tr.speed_kt(atEnd)-plan(7)*3600/1852)),below,...
            'VariableNames',{'sortie','mode','planned_s','dubins_length_m','end_s','captured',...
            'stern_point_error_m','north_course_error_deg','max_level_height_error_m','max_level_speed_error_kt','first_below_sea_s'});
        summary=[summary;row]; %#ok<AGROW>
        writetable(summary,fullfile(folder,'summary.csv'));
        disp(row);
    end
    plotSortie(path,k,plan,T,vs,offset);
end
checkActions(folder,mdl,ws);
assert(all(summary.captured),'At least one sortie missed the moving stern target; see summary.csv.');
end

function tr=logFlight(out,plan,vs,offset)
[r,t]=samples(out,'position_NED_m');
v=samples(out,'velocity_feedback_mps'); cmd=samples(out,'velocity_command_mps');
action=samples(out,'dubins_action'); reached=samples(out,'endpoint_reached');
goal=dubins_reference(plan,plan(6)); T=plan(6)+sum(plan(12:14))/plan(7);
refs=zeros(size(r));
for i=1:numel(t)
    refs(i,:)=dubins_reference(plan,t(i)).';
    if t(i)>T, refs(i,1)=vs*t(i)-offset; end
end
assert(all(isfinite([r v cmd]),'all') && max(abs(vecnorm(cmd,2,2)-plan(7)))<1e-8);
assert(max(abs(diff(t)-0.02))<1e-8);
goalError=vecnorm(r-[vs*t-offset,zeros(size(t)),repmat(goal(3),size(t))],2,2);
tr=array2table([t r v cmd refs action double(reached) vecnorm(v,2,2)*3600/1852 ...
    refs(:,3)-r(:,3) goalError atan2d(v(:,2),v(:,1))],...
    'VariableNames',{'time_s','north_m','east_m','down_m','vn_mps','ve_mps','vd_mps',...
    'cmd_n_mps','cmd_e_mps','cmd_d_mps','ref_n_m','ref_e_m','ref_d_m','action','reached',...
    'speed_kt','altitude_error_m','target_error_m','course_error_deg'});
end

function [data,t]=samples(out,name)
ts=out.logsout.getElement(name).Values;t=ts.Time(:);
if ts.IsTimeFirst, data=reshape(ts.Data,numel(t),[]);else,data=reshape(ts.Data,[],numel(t)).';end
end

function plotSortie(path,k,plan,T,vs,offset)
a=readtable(fullfile(path,'ideal.csv')); b=readtable(fullfile(path,'formal.csv'));
sea=find(b.down_m>0,1);if ~isempty(sea), b=b(1:sea,:);end
f=figure('Visible','off','Color','w','Position',[0 0 980 470]);cleanup=onCleanup(@()close(f));
tl=tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(tl);hold(ax,'on');grid(ax,'on');axis(ax,'equal');
plot(ax,a.ref_e_m,a.ref_n_m,'k-','LineWidth',2.8);
plot(ax,a.east_m,a.north_m,'--','Color',[0 .53 .73],'LineWidth',1.6);
plot(ax,b.east_m,b.north_m,':','Color',[.8 .27 .12],'LineWidth',1.6);
plot(ax,[0 0],[0 vs*T],'-','Color',[.5 .5 .5]);plot(ax,0,vs*T-offset,'kp','MarkerFaceColor','y');
legend(ax,{'Dubins plan','Ideal','Helicopter','Ship course','Stern target at arrival'},'Location','best');
xlabel(ax,'East (m)');ylabel(ax,'North (m)');
ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
plot(ax,a.time_s,-a.ref_d_m,'k-','LineWidth',2);plot(ax,a.time_s,-a.down_m,'--','Color',[0 .53 .73]);plot(ax,b.time_s,-b.down_m,'Color',[.8 .27 .12]);
xlabel(ax,'Time (s)');ylabel(ax,'Altitude (m)'); xline(ax,plan(6),':');xline(ax,T,':');
title(tl,sprintf('Sortie %d  |  R = %.0f m',k,plan(8)));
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
    tr=logFlight(out,p,0,0);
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
