function transition_l1_block(block)
% 离散状态保存指令方向及 L1 参考点进度。在当前拍用实测状态生成下一拍指令。
block.NumDialogPrms=3; % 航路点、初速、L1制导使能
block.NumInputPorts=4;
block.NumOutputPorts=1;
for k=1:4
    block.InputPort(k).Dimensions=3;
    block.InputPort(k).DirectFeedthrough=(k>=3);
end
block.InputPort(3).Dimensions=10;
block.OutputPort(1).Dimensions=3;
block.SampleTimes=[0.02 0];
block.RegBlockMethod('PostPropagationSetup',@setup);
block.RegBlockMethod('InitializeConditions',@init);
block.RegBlockMethod('Outputs',@output);
block.RegBlockMethod('Update',@update);
end

function setup(b)
b.NumDworks=3;
names={'index','fraction','command'};
for k=1:3
    b.Dwork(k).Name=names{k};
    b.Dwork(k).Dimensions=1+2*(k==3);
    b.Dwork(k).DatatypeID=0;
    b.Dwork(k).Complexity='Real';
    b.Dwork(k).UsedAsDiscState=true;
end
end

function init(b)
b.Dwork(1).Data=1;
b.Dwork(2).Data=0;
b.Dwork(3).Data=b.DialogPrm(2).Data(:);
end

function output(b)
if b.DialogPrm(3).Data && b.InputPort(3).Data(1)==0
    b.OutputPort(1).Data=b.Dwork(3).Data;
else
    b.OutputPort(1).Data=b.InputPort(4).Data(:);
end
end

function update(b)
if ~b.DialogPrm(3).Data || b.InputPort(3).Data(1)~=0, return; end
P=b.DialogPrm(1).Data;
pos=b.InputPort(1).Data(:);
v=b.InputPort(2).Data(:);
[idx,f]=reference(P,pos,b.Dwork(1).Data,b.Dwork(2).Data);
b.Dwork(1).Data=idx; b.Dwork(2).Data=f;
u=P(:,idx+1)-P(:,idx);
sight=P(:,idx)+f*u-pos;
v2=dot(v,v); d2=dot(sight,sight);
if v2<=eps || d2<=eps, return; end
lateral=sight-dot(sight,v)/v2*v;
if dot(lateral,lateral)<=1e-4*d2, return; end
a=2*v2/d2*lateral; % L1 的 NED 净加速度，重力项已抵消
cmd=b.Dwork(3).Data; speed=norm(b.DialogPrm(2).Data); unit=cmd/norm(cmd);
a=a-dot(a,unit)*unit;
an=norm(a);
if an>0
    theta=an*0.02/speed;
    u=cos(theta)*unit+sin(theta)*a/an;
    b.Dwork(3).Data=speed*u/norm(u);
end
end

function [idx,f]=reference(P,pos,idx,f)
% 最后一段是沿终端切向的射线。参考点只能前进。
last=size(P,2)-1; stop=idx;
while stop<last && norm(pos-P(:,stop+1))<90, stop=stop+1; end
for k=idx:stop
    u=P(:,k+1)-P(:,k); l2=dot(u,u);
    offset=pos-P(:,k); proj=dot(offset,u)/l2;
    crossError=offset-proj*u;
    disc=60^2-dot(crossError,crossError);
    if disc < -1e-9, continue; end
    half=sqrt(max(0,disc)/l2);
    lower=0; if k==idx, lower=f; end
    upper=1; if k==last, upper=inf; end
    for root=[proj-half,proj+half]
        if root>=lower-1e-12 && root<=upper+1e-12
            idx=k; f=max(lower,min(upper,root)); return
        end
    end
end
u=P(:,idx+1)-P(:,idx); offset=pos-P(:,idx); proj=dot(offset,u)/dot(u,u);
if proj<f, return; end
f=f+0.1;
if proj<f && norm(offset-proj*u)>60, f=proj; end
if idx<last && f>=1, idx=idx+1; f=0; end
end
