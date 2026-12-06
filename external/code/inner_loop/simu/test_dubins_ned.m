function summary=test_dubins_ned(folder)
% Run in a fresh MATLAB session, e.g. test_dubins_ned('/tmp/dubins_results').
% The case trajectories are reconstructed from measured NED knots.
inner=fileparts(fileparts(mfilename('fullpath'))); mdl='HELI_CONT_V_NED';
if nargin<1, folder=tempname; end
if ~isfolder(folder), mkdir(folder); end
[ok,info]=fileattrib(folder); assert(ok); folder=info.Name;
fprintf('Results in %s\n',folder);
addpath(fullfile(inner,'model'),fullfile(inner,'algorithm'));
file=fullfile(inner,'simu',[mdl '.slx']); wasLoaded=bdIsLoaded(mdl);
if wasLoaded
    assert(strcmp(get_param(mdl,'FileName'),file),'A different model with the same name is open.');
else
    load_system(file);
    cleanup=onCleanup(@()close_system(mdl,0)); %#ok<NASGU>
end
h=[mdl '/HELI_CONT/UWV_CONT']; summary=table();
assert(strcmp(get_param([h '/Manual Switch'],'sw'),'0'));
% All cases run through the saved model's root command port.
step=0.02;kn=1852/3600; speed=100*kn;radius=300;
names=["right","left","straight","join","brake"];
for name=names
    duration=ceil(2*pi*radius/speed/step)*step;
    sgn=1;yaw=0;
    if name=="left",sgn=-1;end
    if name=="straight" || name=="brake",sgn=0;duration=30;end
    if name=="join",duration=44;yaw=deg2rad(145);end
    t=(0:step:duration)';course=yaw+sgn*t*speed/radius;s=100*ones(size(t));
    if name=="join"
        course=yaw+speed/radius*(min(t,10)-max(0,min(t-22,10)));
    elseif name=="brake"
        a=min(max((t-5)/8,0),1);s=100-70*(3*a.^2-2*a.^3);
        s(t>=19)=32;s(t>=24)=30;
    end
    cmd=[s.*cos(course) s.*sin(course) zeros(size(t))];

    ds=Simulink.SimulationData.Dataset;ds=ds.addElement(timeseries(cmd,t),'In1');
    in=Simulink.SimulationInput(mdl);in=in.setExternalInput(ds);
    in=in.setBlockParameter([mdl '/HELI_CONT'],'initialYaw',num2str(yaw,17));
    % Skip synthesis of the unselected LPV-Hinf branch in batch.
    in=in.setBlockParameter([h '/LPV_H_inf_u,w,v,psi'],'Commented','on');
    in=in.setModelParameter('StopTime',num2str(duration,17));
    out=sim(in);
    actualCmd=samples(out,'command_kn',t); assert(max(abs(actualCmd-cmd),[],'all')<1e-7,'Root command did not reach the interface.');
    v=samples(out,'velocity_ned_kn',t);gain=samples(out,'port_gain',t);
    native=samples(out,'native_feedback_kn',t);demand=samples(out,'native_reference_mps',t);
    att=samples(out,'euler_perturbation_rad',t);
    raw=samples(out,'hinf_actuators',t);selected=samples(out,'feedback_actuators',t);
    trim=samples(out,'turn_trim',t); total=samples(out,'controller_actuators',t);
    assert(max(abs(total-raw-trim),[],'all')<1e-7,'The original controller must close the loop around the turn trim.');
    assert(isequal(raw,selected) && all(isfinite([v native gain demand att raw]),'all'));
    assert(max(abs(v-native.*gain),[],'all')<1e-7);
    pos=cumtrapz(t,v)*kn;ref=cumtrapz(t,cmd)*kn;
    referr=vecnorm(ref-pos,2,2);
    if name=="right" || name=="left"
        cross=abs(hypot(pos(:,1),pos(:,2)-sgn*radius)-radius);
    else
        cross=vecnorm(pos(:,1:2)-ref(:,1:2),2,2);
    end
    measured=unwrap(atan2(v(:,2),v(:,1)));
    cherr=rad2deg(atan2(sin(measured-course),cos(measured-course)));
    data=array2table([t cmd v native gain demand att pos ref cross referr cherr],...
        'VariableNames',{'t','cmdN','cmdE','cmdD','vN','vE','vD','nativeN','nativeE','nativeD','gain','reqN_mps','reqE_mps','reqD_mps','rollPert_rad','pitchPert_rad','yawPert_rad',...
        'N','E','D','refN','refE','refD','cross_m','distance_m','course_error_deg'});
    writetable(data,fullfile(folder,name+".csv"));
    deltaCourse=rad2deg(measured(end)-measured(1)); endKn=norm(v(end,:));
    maxHeight=max(abs(pos(:,3))); maxSpeed=max(abs(vecnorm(v,2,2)-s));
    if name=="brake"
        % Positive 2 kt near-trim step must be reproduced with unity scale.
        follow=t>=18&t<19; stepEnd=t>=23&t<24;
        passed=all(abs(vecnorm(v(follow,:),2,2)-30)<0.2) && ...
            all(abs(vecnorm(v(stepEnd,:),2,2)-32)<0.2) && all(gain(t>=18)==1) && abs(endKn-30)<0.2;
    else
        passed=max(cross)<2 && maxHeight<1 && maxSpeed<1 && ...
            abs(deltaCourse-rad2deg(course(end)-course(1)))<2;
    end
    row=table(name,t(end),deltaCourse,max(cross),max(referr),maxHeight,maxSpeed,...
        max(abs(cherr)),endKn,gain(1),gain(end),passed,'VariableNames',...
        {'motion','duration_s','turn_deg','max_horizontal_error_m','max_3d_error_m',...
        'max_height_error_m','max_speed_error_kt','max_course_error_deg','final_speed_kt',...
        'initial_gain','final_gain','passed'});
    summary=[summary;row]; %#ok<AGROW>
    writetable(summary,fullfile(folder,'summary.csv')); disp(row);
end
plot_ned(folder);
assert(all(summary.passed),'One or more actions exceeded tolerance; see summary.csv.');
end
function d=samples(o,name,t)
s=o.logsout.getElement(name).Values;assert(numel(s.Time)==numel(t) && max(abs(t-s.Time(:)))<1e-7,'Unexpected time for %s',name);
if s.IsTimeFirst,d=reshape(s.Data,numel(t),[]);else,d=reshape(s.Data,[],numel(t)).';end
end

function plot_ned(folder)
names=["left","right","straight","join"];
f=figure('Visible','off','Color','w','Position',[50 50 1000 700]);
layout=tiledlayout(f,2,2,'Padding','compact','TileSpacing','compact');
for name=names
    q=readtable(fullfile(folder,name+".csv"));ax=nexttile(layout);hold(ax,'on');grid(ax,'on');
    plot(ax,q.refE,q.refN,'k-','LineWidth',2.2);plot(ax,q.E,q.N,'--','Color',[0.05 .45 .72],'LineWidth',1.6);
    plot(ax,q.E(1),q.N(1),'ko','MarkerFaceColor','w');axis(ax,'equal');
    xlabel(ax,'East (m)');ylabel(ax,'North (m)');
    legend(ax,{'Command','Measured','Entry'},'Location','best');
    title(ax,sprintf('%s   |   max. 3D error %.2f m',name,max(q.distance_m)));
end
title(layout,'Fixed H-infinity inner loop   |   100 kt external command, 300 m turn radius');
exportgraphics(f,fullfile(folder,'dubins_actions.png'),'Resolution',150);close(f);
q=readtable(fullfile(folder,'brake.csv'));f=figure('Visible','off','Color','w','Position',[0 0 880 560]);
tl=tiledlayout(f,2,1,'Padding','compact','TileSpacing','compact');ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
plot(ax,q.t,vecnorm(q{:,{'cmdN','cmdE','cmdD'}},2,2),'k-','LineWidth',2);
plot(ax,q.t,vecnorm(q{:,{'vN','vE','vD'}},2,2),'--','Color',[.05 .45 .72],'LineWidth',1.6);
plot(ax,q.t,vecnorm(q{:,{'nativeN','nativeE','nativeD'}},2,2),'Color',[.76 .31 .10],'LineWidth',1.3);
ylabel(ax,'Speed (kt)');legend(ax,{'External demand','External measured','Native measured'},'Location','best');
ax=nexttile(tl);plot(ax,q.t,q.gain,'LineWidth',1.6);grid(ax,'on');ylabel(ax,'Feedback gain');xlabel(ax,'Time (s)');
title(tl,'Velocity scaling during deceleration and near-trim speed changes');
exportgraphics(f,fullfile(folder,'velocity_scaling.png'),'Resolution',150);close(f);
end
