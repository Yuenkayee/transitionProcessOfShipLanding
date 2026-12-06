function transition_shared_worker(workDir,modelFile,outDir)
% 已登录的会话在分片结束（含异常或取消）后可再次接收任务。
assert(~bdIsLoaded('Close_Loop_transition'),'请先关闭共享会话中已打开的同名模型。');
origin=pwd;
oldModel=getenv('TRANSITION_MODEL');
oldConfig=Simulink.fileGenControl('getConfig');
oldVisible=get(groot,'defaultFigureVisible');
oldRecord=Simulink.sdi.getRecordData;
cleanup=onCleanup(@()restore(origin,oldModel,oldConfig,oldVisible,oldRecord));
cd(workDir);
setenv('TRANSITION_MODEL',modelFile);
transition_dependencies;
transition_worker('任务.json',outDir);
end

function restore(origin,oldModel,oldConfig,oldVisible,oldRecord)
cd(origin);
setenv('TRANSITION_MODEL',oldModel);
set(groot,'defaultFigureVisible',oldVisible);
Simulink.sdi.setRecordData(oldRecord);
Simulink.fileGenControl('setConfig','config',oldConfig);
end
