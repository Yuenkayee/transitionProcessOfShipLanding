function transition_dependencies
assert(~isMATLABReleaseOlderThan("R2024b"),'此模型需要 MATLAB R2024b 或更新版本');
functions={'sim','dubinsConnection','fsolve','ss','hinfsyn'};
products={'Simulink','Navigation_Toolbox','Optimization_Toolbox','Control_Toolbox','Robust_Toolbox'};
for k=1:numel(products)
    if isempty(which(functions{k})), error('batch:MissingProduct','缺少软件组件：%s',products{k}); end
    [ok,msg]=license('checkout',products{k});
    assert(ok,'许可证不可用：%s，%s',products{k},msg);
end
fprintf('依赖和许可证检查通过，MATLAB %s。\n',version('-release'));
end
