function heli_guidance_block(block)
block.NumInputPorts = 2;
block.NumOutputPorts = 2;
for index = 1:2
    block.InputPort(index).Dimensions = 3;
    block.InputPort(index).DirectFeedthrough = true;
end
block.OutputPort(1).Dimensions = 3;
block.OutputPort(2).Dimensions = 1;
block.SampleTimes = [0.02 0];
block.RegBlockMethod('Outputs', @outputs);
end

function outputs(block)
bridge = evalin('base','heliBridge');
state = [block.CurrentTime; block.InputPort(1).Data(:); block.InputPort(2).Data(:)];
bridge.writer.println(strtrim(sprintf('%.17g ',state)));
reply = sscanf(char(bridge.reader.readLine()),'%f');
assert(numel(reply)==4 && all(isfinite(reply)), '制导进程未返回有效速度指令。');
block.OutputPort(1).Data = reply(1:3);
block.OutputPort(2).Data = reply(4);
end
