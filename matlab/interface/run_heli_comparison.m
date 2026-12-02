function run_heli_comparison(root, output, replay, diagnose)
if nargin < 3
    replay = false;
end
if nargin < 4
    diagnose = false;
end
inner = fullfile(root,'matlab','model','inner_loop');
addpath(genpath(inner));
params = load(fullfile(inner,'datas','landingParam.mat'));
fields = fieldnames(params);
for index = 1:numel(fields)
    assignin('base',fields{index},params.(fields{index}));
end
mdl = 'HELI_CONT_V_NED';
modelSource = fullfile(inner,'simu');
if diagnose
    modelSource = getenv('HELI_BASELINE');
end
copyfile(fullfile(modelSource,[mdl '.slx']),fullfile(output,[mdl '.slx']));
load_system(fullfile(output,[mdl '.slx']));
cleanup = onCleanup(@() close_system(mdl,0));
hasOutputFilter = getSimulinkBlockHandle([mdl '/HELI_CONT/Filter']) ~= -1;
interface.initial_feedback_gain = 0.3 * 3.333;
if hasOutputFilter
    interface.initial_feedback_gain = 1;
end
interface.command_law = 'constant_speed_direction';
if replay
    interface.command_law = 'replay';
end
writelines(string(jsonencode(interface)),fullfile(output,'interface.json'));
Simulink.fileGenControl('set','CacheFolder',fullfile(output,'cache'), ...
    'CodeGenFolder',fullfile(output,'codegen'),'createDir',true);
delete_line(mdl,'In1/1','HELI_CONT/1');
delete_block([mdl '/In1']);
delete_line(mdl,'HELI_CONT/1','Terminator/1');
delete_block([mdl '/Terminator']);
add_block('simulink/Math Operations/Gain',[mdl '/To knots'],'Gain','3600/1852');
add_block('simulink/Math Operations/Gain',[mdl '/To SI'],'Gain','1852/3600');
add_block('simulink/Continuous/Integrator',[mdl '/Position'],'InitialCondition','heliPosition');
if replay
    add_block('simulink/Sources/From Workspace',[mdl '/Replay'], ...
        'VariableName','heliCommand','Interpolate','off','SampleTime','0.02', ...
        'OutputAfterFinalValue','Holding final value');
    add_line(mdl,'Replay/1','To knots/1');
    for pair = {'To knots/1','knotsSent'; 'To SI/1','actualVelocity'; 'Position/1','actualPosition'}'
        add_block('simulink/Sinks/To Workspace',[mdl '/' pair{2}], ...
            'VariableName',pair{2},'SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','0.02');
        add_line(mdl,pair{1},[pair{2} '/1']);
    end
else
    add_block('simulink/Discrete/Unit Delay',[mdl '/Velocity command'], ...
        'InitialCondition','heliInitialVelocity','SampleTime','0.02');
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[mdl '/Guidance'], ...
        'FunctionName','heli_guidance_block');
    add_block('simulink/Sinks/Stop Simulation',[mdl '/Reached']);
    add_line(mdl,'Guidance/1','Velocity command/1');
    add_line(mdl,'Velocity command/1','To knots/1');
    add_line(mdl,'Position/1','Guidance/1');
    add_line(mdl,'To SI/1','Guidance/2');
    add_line(mdl,'Guidance/2','Reached/1');
end
add_line(mdl,'To knots/1','HELI_CONT/1');
add_line(mdl,'HELI_CONT/1','To SI/1');
add_line(mdl,'To SI/1','Position/1');
set_param(mdl,'StopTime','180','SaveFormat','Dataset');
set_param([mdl '/HELI_CONT/UWV_CONT/Inner system/Integrator'],'InitialCondition','heliPerturbation');
transform = [mdl '/HELI_CONT/nedToUwv'];
delete_line(transform,'filter_phi,theta,psi/1','MATLAB System/2');
add_block('simulink/Math Operations/Bias',[transform '/Absolute attitude'],'Bias','euler_0');
add_line(transform,'filter_phi,theta,psi/1','Absolute attitude/1');
add_line(transform,'Absolute attitude/1','MATLAB System/2');
if replay
    controller = [mdl '/HELI_CONT/UWV_CONT'];
    for pair = {'ref/1','bodyReference'; 'Inner system/2','plantPerturbation'}'
        add_block('simulink/Sinks/To Workspace',[controller '/' pair{2}], ...
            'VariableName',pair{2},'SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','0.02');
        add_line(controller,pair{1},[pair{2} '/1']);
    end
end
caseCount = 3;
if diagnose
    assert(replay,'诊断试验仅向内环回放输入');
    caseCount = 5;
    add_block('simulink/Sinks/To Workspace',[mdl '/HELI_CONT/unfilteredKnots'], ...
        'VariableName','unfilteredKnots','SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','0.02');
    add_line([mdl '/HELI_CONT'],'MATLAB Function1/1','unfilteredKnots/1');
end
for number = 1:caseCount
    name = sprintf('case_%02d',number);
    folder = fullfile(output,name);
    if replay
        ideal = folder;
    else
        mkdir(folder);
        ideal = fullfile(root,'runs','guidance_demo',name);
    end
    data = readmatrix(fullfile(ideal,'tracking.csv'),'NumHeaderLines',1);
    position = data(1,2:4)';
    velocity = data(1,5:7)';
    assignin('base','heliPosition',position);
    assignin('base','heliInitialVelocity',velocity);
    knots = velocity * (3600/1852);
    assert(hypot(velocity(1),velocity(2))>1e-8,'水平初速为零时不能由首段确定机头朝向');
    assert(norm(knots)^2>10,'当前初始化只适用于 HELI_CONT 的正常速度指令分支');
    attitude = params.euler_0;
    attitude(3) = atan2(velocity(2),velocity(1));
    assignin('base','euler_0',attitude);
    converter = nedVelToBody;
    delta = zeros(9,1);
    delta([1 5 2]) = converter(knots*0.3*0.514444,attitude) - params.V_0;
    assignin('base','heliPerturbation',delta);
    if hasOutputFilter
        % 历史闭环副本的端口有三个输出滤波器，回放时复现其原始初态。
        initial = Simulink.SimulationData.Dataset;
        filters = {'Transfer Fcn','Transfer Fcn1','Transfer Fcn2'};
        for index = 1:numel(filters)
            state = Simulink.SimulationData.State;
            state.BlockPath = Simulink.SimulationData.BlockPath([mdl '/HELI_CONT/Filter/' filters{index}]);
            state.Label = 'CSTATE';
            state.Values = timeseries(knots(index),0);
            initial = initial.addElement(state);
        end
        assignin('base','heliInitial',initial);
        set_param(mdl,'LoadInitialState','on','InitialState','heliInitial');
    end
    if replay
        command = readmatrix(fullfile(folder,'command.csv'),'NumHeaderLines',1);
        assignin('base','heliCommand',timeseries(command(:,2:4),command(:,1)));
        set_param(mdl,'StopTime',num2str(command(end,1),17));
        result = sim(mdl,'ReturnWorkspaceOutputs','on');
        logged = table(command(:,1),'VariableNames',{'time_s'});
        keys = {'north_m','east_m','down_m'; 'vn_m_s','ve_m_s','vd_m_s'; 'cmd_n_kn','cmd_e_kn','cmd_d_kn'};
        signals = {'actualPosition','actualVelocity','knotsSent'};
        for idx = 1:numel(signals)
            signal = result.get(signals{idx});
            assert(numel(signal.Time)==height(logged) && max(abs(signal.Time(:)-logged.time_s))<1e-8, ...
                '回放时间与指令不同步');
            values = signal.Data;
            if ~signal.IsTimeFirst
                values = permute(values,[ndims(values),1:ndims(values)-1]);
            end
            logged = [logged,array2table(reshape(values,height(logged),3),'VariableNames',keys(idx,:))];
        end
        writetable(logged,fullfile(folder,'response.csv'));
        referenceSignal = result.get('bodyReference');
        plantSignal = result.get('plantPerturbation');
        if diagnose
            rawSignal = result.get('unfilteredKnots');
            raw = sampleMatrix(rawSignal,logged.time_s);
            body = sampleMatrix(referenceSignal,logged.time_s);
            states = sampleMatrix(plantSignal,logged.time_s);
            diagNames = {'time_s','raw_n_m_s','raw_e_m_s','raw_d_m_s','ref_du','ref_dw','ref_dv','ref_dpsi', ...
                'du','dw','dv','dpsi','dphi','dtheta'};
            writetable(array2table([logged.time_s,raw*(1852/3600),body,states(:,[1 2 5 9 8 4])], ...
                'VariableNames',diagNames),fullfile(folder,'internal.csv'));
        end
        assert(referenceSignal.Time(1)==0 && plantSignal.Time(1)==0,'缺少零时刻的内环信号');
        bodyRef = getdatasamples(referenceSignal,1);
        plant = getdatasamples(plantSignal,1);
        plant = plant(:);
        residual = bodyRef(:) - plant([1 2 5 9]);
        toNed = bodyToNedVel;
        actualNed = toNed([params.V_0+plant([1 5 2]);attitude+plant([8 4 9])]);
        directionError = atan2d(norm(cross(actualNed,velocity)),dot(actualNed,velocity));
        cmdStep = norm(logged{2,8:10}-logged{1,8:10})*(1852/3600);
        init = table(mod(rad2deg(attitude(3)),360),directionError,norm(residual(1:3)),abs(residual(4)), ...
            norm(plant([1 5 2])),cmdStep,'VariableNames',{'yaw_deg','initial_velocity_direction_error_deg', ...
            'controller_velocity_error_m_s','controller_yaw_error_rad','body_perturbation_m_s','cmd_first_increment_m_s'});
        writetable(init,fullfile(folder,'initialization.csv'));
        assert(directionError<1e-8 && norm(residual)<1e-8,'初始速度方向或内环指令与实际状态不一致');
    else
        builder = java.lang.ProcessBuilder({getenv('HELI_PYTHON'),'-u','-m','ship_landing.adapters.heli_bridge', ...
            ideal,fullfile(folder,'formal.csv'),get_param([mdl '/Velocity command'],'SampleTime')});
        builder.redirectError(java.io.File(fullfile(folder,'bridge_errors.log')));
        proc = builder.start();
        bridge.writer = java.io.PrintWriter(proc.getOutputStream(),true);
        bridge.reader = java.io.BufferedReader(java.io.InputStreamReader(proc.getInputStream()));
        assignin('base','heliBridge',bridge);
        worker = onCleanup(@() proc.destroy());
        sim(mdl);
        bridge.writer.close();
        assert(proc.waitFor()==0,'制导进程异常退出');
        clear worker
    end
    fprintf('%s: finished\n',name);
end
end

function values = sampleMatrix(signal,time)
assert(numel(signal.Time)==numel(time) && max(abs(signal.Time(:)-time))<1e-8,'诊断记录时间不同步');
values = signal.Data;
if ~signal.IsTimeFirst
    values = permute(values,[ndims(values),1:ndims(values)-1]);
end
values = reshape(values,numel(time),[]);
end
