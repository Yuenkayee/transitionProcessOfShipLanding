function transition_plot(mdl, phase)
% StartFcn/StopFcn for the live NED trajectory view in normal simulation.
persistent runs
if isempty(runs)
    runs = struct();
end
if isfield(runs,mdl)
    previous = runs.(mdl);
    runs = rmfield(runs,mdl);
    if ishandle(previous.listener)
        delete(previous.listener);
    end
    if strcmp(phase,'stop')
        previous.finish();
    end
end
if strcmp(phase,'start')
    runs.(mdl) = observePosition(mdl);
end
end

function run = observePosition(mdl)
ws = get_param(mdl,'ModelWorkspace');
planned = getVariable(ws,'plannedNED');
reference = getVariable(ws,'referenceNED');
initial = getVariable(ws,'initialPosition');
after = getVariable(ws,'afterTarget');
shipSpeed = getVariable(ws,'dubinsShipSpeed');
sortie = get_param([mdl '/Flight plan'],'Sortie');
tag = ['trajectory_' mdl];
fig = findall(groot,'Type','figure','Tag',tag);
position = zeros(3,1024);
count = 0;
lastTime = -inf;
seaTime = NaN;
curves = gobjects(1,2);
targets = gobjects(1,2);
heading = gobjects(1);
makeFigure();
render('运行中');
lastDraw = tic;
run.listener = add_exec_event_listener([mdl '/NED position'],'PostOutputs',@sample);
run.finish = @finish;

    function sample(block,~)
        if ~isnan(seaTime) || ~block.IsMajorTimeStep || block.CurrentTime <= lastTime
            return
        end
        count = count + 1;
        if count > size(position,2)
            position(:,end+1024) = 0;
        end
        position(:,count) = block.OutputPort(1).Data(:);
        lastTime = block.CurrentTime;
        if count>1 && position(3,count)>=0
            % Show the flight up to the first crossing. Raw solver logs continue.
            seaTime=lastTime;
            prev=position(:,count-1);curr=position(:,count);
            position(:,count)=prev-prev(3)/(curr(3)-prev(3))*(curr-prev);
        end
        if isgraphics(fig) && (count == 2 || toc(lastDraw) >= 0.1)
            render('运行中');
            lastDraw = tic;
        end
    end

    function finish()
        if ~isgraphics(fig)
            makeFigure();
        end
        render('已结束');
        drawnow;
    end

    function makeFigure()
        if isempty(fig) || ~isgraphics(fig)
            fig = figure('Tag',tag,'NumberTitle','off','Color','w',...
                'Units','normalized','Position',[0.12 0.19 0.72 0.58]);
        else
            clf(fig);
            figure(fig);
        end
        tiles = tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
        fig.Name = sprintf('过渡阶段航迹 · 架次 %s',sortie);
        heading = title(tiles,' ');
        for k = 1:2
            ax = nexttile(tiles);
            hold(ax,'on');
            ref = routeLine(ax,reference,k==2,'-',...
                'Color',[0.13 0.40 0.68],'LineWidth',1.3);
            pts = routeLine(ax,planned,k==2,'o',...
                'Color',[0.28 0.31 0.34],'MarkerSize',4);
            curves(k) = routeLine(ax,initial,k==2,'-',...
                'Tag','actualTrajectory','Color',[0.82 0.29 0.11],'LineWidth',1.8,...
                'Marker','.','MarkerSize',14,'MarkerIndices',1);
            targets(k) = routeLine(ax,[-after(1);0;-after(2)],k==2,'p',...
                'MarkerFaceColor',[0.98 0.77 0.25],'Color',[0.30 0.24 0.12],'MarkerSize',10);
            grid(ax,'on');
            xlabel(ax,'东 E (m)'); ylabel(ax,'北 N (m)');
            if k == 1
                axis(ax,'equal');
                axis(ax,'padded');
                title(ax,'水平航迹');
            else
                view(ax,35,24);
                zlabel(ax,'海面高度 −D (m)');
                title(ax,'三维航迹');
            end
        end
        key = legend(ax,[pts ref curves(2) targets(2)],...
            {'动作切换点','Dubins 规划航迹','实际航迹','AfterTransition 移动目标'},'Orientation','horizontal');
        key.Layout.Tile = 'south';
    end

    function render(status)
        if count > 0
            set(curves,'XData',position(2,1:count),'YData',position(1,1:count),...
                'MarkerIndices',count);
            curves(2).ZData = -position(3,1:count);
            set(targets,'YData',shipSpeed*lastTime-after(1));
        end
        if ~isnan(seaTime), status='首次越过海面'; end
        heading.String = sprintf('架次 %s · %s · %.2f s',sortie,status,max(0,lastTime));
        drawnow limitrate;
    end
end

function line = routeLine(ax,ned,is3D,varargin)
if is3D
    line = plot3(ax,ned(2,:),ned(1,:),-ned(3,:),varargin{:});
else
    line = plot(ax,ned(2,:),ned(1,:),varargin{:});
end
end
