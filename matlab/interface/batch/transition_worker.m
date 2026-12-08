function transition_worker(jobFile,output)
% 一个独立 MATLAB 进程处理一组算例；所有临时模型设置仅在内存中生效。
root=fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(fullfile(root,'matlab','interface'));
set(groot,'defaultFigureVisible','off');
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'), ...
    'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
Simulink.sdi.setRecordData(true);
mdl='Close_Loop_transition';
load_system(getenv('TRANSITION_MODEL'));
cleanup=onCleanup(@()close_system(mdl,0));
set_param(mdl,'InitFcn','','StartFcn','','StopFcn','','SaveOutput','off','SaveTime','off', ...
    'Solver','ode4','FixedStep','0.02','SignalLogging','on');
uw=[mdl '/HELI_CONT_V_NED/UWV_CONT'];
inner=[uw '/Inner system']; ceti=[inner '/CETI'];
noise=[ceti '/' sprintf('Band-Limited\nWhite Noise')];
filter=[ceti '/MATLAB System2'];
assert(strcmp(get_param(filter,'System'),'CETI'),'未找到 CETI 模型');
assert(strcmp(get_param([uw '/Manual Switch'],'sw'),'0') && ...
    strcmp(get_param([uw '/H_inf_u,w,v,psi/MATLAB System'],'System'),'H_inf'),'未选用 H∞ 控制器');
set_param([uw '/LPV_H_inf_u,w,v,psi'],'Commented','on');
set_param([mdl '/Manual Switch'],'sw','0');
mask=[mdl '/Flight plan']; ws=get_param(mdl,'ModelWorkspace');
set_param(mask,'EntryAttitude','Course aligned','h_afterTransition','50','d_afterTransition','95');
set_param(noise,'Cov','1.0','Ts','0.02');
set_param(filter,'sigma_w','3','Ts','0.02');
% 保留原连线上的指令记录，另由单位转换后的端口核对实际下发的指令。
delete_line(mdl,'Dubins tracking/1','mps to knots/1');
name='Batch guidance';
assignin(ws,'batchPoints',[0 50;0 0;0 0]);
assignin(ws,'initialVelocity',[1;0;0]); assignin(ws,'batchL1',false);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[mdl '/' name], ...
    'FunctionName','transition_l1_block','Parameters','batchPoints, initialVelocity, batchL1');
ports={'NED position/1','knots to mps/1','Transition state/1','Dubins tracking/1'};
for k=1:4, add_line(mdl,ports{k},sprintf('%s/%d',name,k)); end
add_line(mdl,[name '/1'],'mps to knots/1');
mark(noise,'noise_input'); mark(ceti,'gust_rad'); mark([inner '/Manual Switch'],'before_gust');
mark([inner '/Plus'],'plant_input'); mark([mdl '/' name],'issued_mps');
jobs=jsondecode(fileread(jobFile));
for k=1:numel(jobs)
    c=jobs(k);
    fprintf('开始算例 %s，方法 %s，来流 %g 米/秒，扰动编号 %d\n',c.id,c.method,c.wind,c.seed);
    rec=struct('caseInfo',c,'status','无效','message','','plan',[],'arrival',NaN, ...
        'trace',struct(),'clocks',struct(),'time',[],'trim',[],'points',[]);
    try
        set_param(mask,'v_heli',num2str(c.speed),'v_ship',num2str(c.ship), ...
            'r_dubins',num2str(c.radius),'d_dubins',num2str(c.distance));
        set_param(filter,'Uinf',num2str(c.wind)); set_param(noise,'seed',num2str(c.seed));
        rec.environment=[str2double(get_param(noise,'Cov')),str2double(get_param(noise,'Ts')), ...
            str2double(get_param(noise,'seed')),str2double(get_param(filter,'Uinf')), ...
            str2double(get_param(filter,'sigma_w'))];
        assert(isequal(rec.environment,[1 .02 c.seed c.wind 3]),'扰动配置不一致');
        transition_init(mdl,c);
        rec.plan=getVariable(ws,'dubinsPlan'); rec.arrival=getVariable(ws,'dubinsArrival');
        rec.trim=getVariable(ws,'euler_0');
        rec.points=waypoints(rec.plan);
        rec.useL1=strcmp(c.method,'C');
        assignin(ws,'batchPoints',rec.points); assignin(ws,'batchL1',rec.useL1);
        [out,rec.message]=simulate(mdl);
        [rec.trace,rec.time,rec.clocks,rec.channels]=archive(out);
        s=rec.trace;
        assert(~isempty(rec.time),'没有采样记录');
        last=find(s.position_NED_m(:,3)>=0,1);
        if isempty(last), last=numel(rec.time); end
        ix=1:last;
        assert(max(abs(s.issued_mps(ix,:)-s.command_kn(ix,:)*(1852/3600)),[],'all')<1e-8,'速度端口单位不符');
        assert(max(abs(s.plant_input(ix,:)-s.before_gust(ix,:)-s.gust_rad(ix,:)),[],'all')<1e-7,'CETI 扰动未按四通道施加');
        assert(norm(s.velocity_feedback_mps(1,:).'-getVariable(ws,'initialVelocity'))<1e-5,'首帧速度不符');
        rec.status='已运行';
        if ~isempty(rec.message), rec.status='积分中断'; end
    catch ME
        if strcmp(ME.identifier,'dubins:InterceptGap'), rec.status='规划失败'; else, rec.status='无效'; end
        rec.message=getReport(ME,'extended','hyperlinks','off');
    end
    if ~isempty(rec.message), fprintf(2,'%s\n',rec.message); end
    dest=fullfile(output,'架次',[c.id '.mat']);
    tmp=[dest '.partial.mat'];
    % 完全相等的记录只存一份；通道来源与独立时间轴仍逐一保留。
    rec.aliases=struct();
    keys=fieldnames(rec.trace);
    for j=1:numel(keys)
        for h=1:j-1
            target=keys{h}; key=keys{j};
            if isfield(rec.trace,target) && isequaln(rec.trace.(key),rec.trace.(target))
                rec.aliases.(key)=target;
                rec.trace=rmfield(rec.trace,key);
                break
            end
        end
    end
    save(tmp,'-struct','rec','-v7');
    [ok,msg]=movefile(tmp,dest,'f');assert(ok,msg);
    fprintf('完成算例 %s %s\n',c.id,rec.status);
    Simulink.sdi.clear;
end
end

function mark(block,name)
p=get_param(block,'PortHandles');
set_param(p.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name);
end

function points=waypoints(p)
ends=p(6)+[0;cumsum(p(12:14))]/p(7);
times=0;
for stop=ends.'
    start=times(end);
    if stop-start<1e-10, continue; end
    grid=linspace(start,stop,1+max(1,round((stop-start)*p(7)/50)));
    times=[times grid(2:end)]; %#ok<AGROW>
end
points=zeros(3,numel(times)+1);
for k=1:numel(times),points(:,k)=dubins_reference(p,times(k));end
% 末端的北向射线用于到达时刻之后的参考点搜索。
points(:,end)=points(:,end-1)+[50;0;0];
end

function [out,message]=simulate(mdl)
out=sim(mdl,'CaptureErrors','on','StopTime','inf');
message=char(out.ErrorMessage);
if isempty(message), return; end
stamp=regexp(message,'(?:时间|time)\s*[''"]?([0-9]+(?:\.[0-9]+)?)','tokens','once','ignorecase');
if isempty(stamp) || ~contains(message,'Integrator','IgnoreCase',true)
    error('batch:Simulation','%s',message);
end
% 保留原始异常，并从相同初值和种子重放到最后一个完整的采样点。
stop=max(0,0.02*(floor(str2double(stamp{1})/.02)-1));
out=sim(mdl,'StopTime',num2str(stop,17));
end

function [s,time,clocks,channels]=archive(out)
ds=out.logsout;
time=ds.getElement('position_NED_m').Values.Time(:);
s=struct(); clocks=struct(); channels=struct();
for k=1:ds.numElements
    a=ds.getElement(k); key=a.Name;
    if ~isvarname(key) || isfield(s,key), key=sprintf('channel_%d',k); end
    channels.(key)=struct('name',a.Name,'block',{a.BlockPath.convertToCell()},'port',a.PortIndex);
    ts=a.Values; t=ts.Time(:);
    if ts.IsTimeFirst,s.(key)=reshape(ts.Data,numel(t),[]);else,s.(key)=reshape(ts.Data,[],numel(t)).';end
    if ~isequal(time,t),clocks.(key)=t;end
end
end
