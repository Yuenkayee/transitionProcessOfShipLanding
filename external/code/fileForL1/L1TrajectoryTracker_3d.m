% 该代码是从C++代码转写过来的
% 函数的debug检查顺序：
% 1. 运算符号是否有误
% 2. 数组检索是否更正
% 3. 重载函数是否改名
% 4. 各函数下变量的存在周期是否正确，是否有没定义或者因为是类的私有变量而没有作为输入的变量
% 5. 条件语句，循环语句是否正确
% 注意 matlab 函数都是从 1 开始编号数组的

% 这是三维L1制导的函数,包含在仿真过程中单步迭代所需的全部流程
function [nx,ny,nz,rp_idx,rp_prop]  = L1TrajectoryTracker_3d(rp_idx,rp_prop,currentPosition,currentVelocity)
loadPath = '/Users/yuanjiayi/Desktop/模型和算法/transitionProcessOfShipLanding/external/code/fileForL1';
% data = load([loadPath 'dataOfTrajectoryPoint.mat']);
data = load([loadPath 'dataOfTrajectoryPointTest.mat']);
L1_distance = 60;
rp.idx = rp_idx;
rp.proportion = rp_prop;
rp = referencePointSeacher(rp,currentPosition, L1_distance,data);
[nx,ny,nz] = L1TrackingLaw(rp,currentPosition, currentVelocity);
rp_idx = rp.idx;
rp_prop = rp.proportion;
end


% 这是通过路径点结构体得到路径点坐标的函数
function wayPointCoordinate = wayPointGenerator1(p)
loadPath = '~/Desktop/fileForL1/';
% data = load([loadPath 'dataOfTrajectoryPoint.mat']);
data = load([loadPath 'dataOfTrajectoryPointTest.mat']);
idx = p.idx;
commandPoint = data.pos(:,idx);
    if (idx < data.sizeData)
            direct = data.pos(:,idx + 1) - data.pos(:,idx);
    else 
            direct = data.pos(:,idx) - data.pos(:,idx - 1);
    end
wayPointCoordinate = commandPoint + p.proportion * direct;
end


% 这是计算参考点到飞行器距离的函数，主要用于寻找参考点的位置
function er = errorCalculator(p,L1_distance,currentPosition)
er = norm(currentPosition - wayPointGenerator1(p)) - L1_distance;
end


% 这是用二分法求零点的函数
function midPoint = fzeroo(leftPoint,rightPoint,tol,currentPosition,L1_distance)
count = 0;
re = 1;
    midPoint.idx = leftPoint.idx;
    midPoint.proportion = (leftPoint.proportion + rightPoint.proportion) / 2;
while re >= tol
    if  sign(errorCalculator(leftPoint,L1_distance,currentPosition)) * sign(errorCalculator(rightPoint,L1_distance,currentPosition)) < 0
            if sign(errorCalculator(midPoint,L1_distance,currentPosition)) * sign(errorCalculator(rightPoint,L1_distance,currentPosition)) < 0
                leftPoint.idx  = midPoint.idx;
                leftPoint.proportion  = midPoint.proportion;
            else
                rightPoint.idx = midPoint.idx;
                rightPoint.proportion = midPoint.proportion;
            end
    else 
        % 如果搜索范围设置不合理（左右两端的函数值同号时），函数就会报错： Setting Error ，并直接终止循环。
            disp('Setting Error');
            break;
    end
        count = count + 1;
        re = abs(errorCalculator(leftPoint,L1_distance,currentPosition)) + abs(errorCalculator(rightPoint,L1_distance,currentPosition));
        if count >= 40
        
        % 如果迭代次数超过了40次，而误差范围仍然没有到终止迭代的允许范围，则也终止循环。
        % 但一般情况下，只要左右两端设置合理，函数均会在迭代次数内达到允许误差范围。
        
        disp( 'cout << "Maximum number of iterations reached." << endl');
            break;
        end
    midPoint.idx = leftPoint.idx;
    midPoint.proportion = (leftPoint.proportion + rightPoint.proportion) / 2;
end
end

% 这是检测是否存在参考点的函数
function CheckVal = L1ExistenceCheck(leftPoint, rightPoint,referencePoint, currentPosition, L1_distance, idxMax) 
    vectorLeftPoint = wayPointGenerator1(leftPoint) - currentPosition;
    vectorRightPoint = wayPointGenerator1(rightPoint) - currentPosition;
    vectorWay = wayPointGenerator1(rightPoint) - wayPointGenerator1(leftPoint);
    vectorPerpendicular = 1 /norm(vectorWay) / norm(vectorWay) * cross(vectorWay, cross(vectorWay, (currentPosition - wayPointGenerator1(leftPoint))));
    perpendicularPoint = wayPointGenerator2(leftPoint, rightPoint, vectorPerpendicular + currentPosition);
  
 % ***** %
 % 确定向前搜索的上限
  % if (leftPoint.idx < referencePoint.idx + 5)
  if (leftPoint.idx < idxMax)
        if ( perpendicularPoint.proportion > leftPoint.proportion && perpendicularPoint.proportion < rightPoint.proportion)
                if(norm(vectorPerpendicular) <= L1_distance)
                        if(norm(vectorLeftPoint) >= L1_distance)
                            CheckVal = 2;
                        elseif(norm(vectorRightPoint) >= L1_distance)
                            CheckVal = 3;
                        else
                            CheckVal = 11;
                        end
                else
                    CheckVal = 12;
                end
            %下面是钝角的情况
        elseif((errorCalculator(leftPoint,L1_distance,currentPosition) * errorCalculator(rightPoint,L1_distance,currentPosition)) <= 0)
            CheckVal = 1;
        else
            CheckVal = 13;
        end
  else
      CheckVal = 4;
  end

end


% 这是根据已知坐标的目标点所在区域左右点的信息确定 WayPoint 格式的目标点的函教(主要会用到求解垂直点的问题上)
function targetPoint = wayPointGenerator2(leftPoint, ~, targetpoint) 
    leftTrackPoint.proportion = 0;
    leftTrackPoint.idx = leftPoint.idx;
    rightTrackPoint.proportion = 1;
    rightTrackPoint.idx = leftPoint.idx;
    vectorWay = wayPointGenerator1(rightTrackPoint) - wayPointGenerator1(leftTrackPoint);
    vectorTarget = targetpoint - wayPointGenerator1(leftTrackPoint);
    targetPoint.idx = leftPoint. idx;
    targetPoint.proportion =sign(vectorWay' * vectorTarget) * norm(targetpoint - wayPointGenerator1(leftTrackPoint)) / norm(wayPointGenerator1(rightTrackPoint) - wayPointGenerator1(leftTrackPoint));

end

function idxMax = idxSearchBoundadry(referencePoint, currentPosition, L1_distance, sizedata)
    idxSearchMax.proportion = 0;
    idxSearchMax.idx = referencePoint.idx + 1;
    if (referencePoint.idx <= sizedata - 1)
        while ( norm(wayPointGenerator1(idxSearchMax) - currentPosition) < 1.5 * L1_distance && idxSearchMax.idx <= sizedata - 1 )
            idxSearchMax.idx = idxSearchMax.idx + 1;
        end
    end
    idxMax = idxSearchMax.idx;
end

% 这是在规划路径上搜寻参考点的函数
function referencePoint = referencePointSeacher(referencePoint,currentPosition, L1_distance,data)
    % 首先给左端点赋值
    leftPoint.idx = referencePoint.idx;
    leftPoint.proportion = referencePoint.proportion;
    rightPoint.idx = leftPoint.idx;
    rightPoint.proportion = leftPoint.proportion + 0.1;
    idxMax = idxSearchBoundadry(referencePoint, currentPosition, L1_distance, data.sizeData);
    % 下面是判断搜索区段是否存在L1的判据
    % vectorLeftPoint = wayPointGenerator1(leftPoint) - currentPosition;
    % vectorRightPoint = wayPointGenerator1(rightPoint) - currentPosition;
    % vectorWay = wayPointGenerator1(rightPoint) - wayPointGenerator1(leftPoint);
    % vectorPerpendicular = 1 / norm(vectorWay) / norm(vectorWay) * cross(vectorWay, cross(vectorWay, currentPosition - wayPointGenerator1(leftPoint))) + currentPosition;

    % 这是获取二分法搜索范围（左右点）的代码，包含了切换指令点的逻辑和搜索到最后一个指令点之后的逻辑
    if((rightPoint.proportion > 1) && ( rightPoint.idx < data.sizeData))
        rightPoint.proportion = 1;
        if (L1ExistenceCheck(leftPoint,rightPoint,referencePoint, currentPosition, L1_distance, idxMax) >10)
            leftPoint.proportion = 0;
            rightPoint.proportion = leftPoint.proportion + 0.1;
            leftPoint.idx = leftPoint.idx + 1;
            rightPoint.idx = leftPoint.idx;
        end
    end
    while (L1ExistenceCheck(leftPoint, rightPoint,referencePoint, currentPosition, L1_distance, idxMax) > 10) 

        if(rightPoint.proportion < 0.899)
            leftPoint.proportion = leftPoint.proportion + 0.1;
            rightPoint.proportion = leftPoint.proportion + 0.1;
        elseif(rightPoint.idx < data.sizeData)
            % disp('switch tracePoint logic');
            leftPoint.idx = rightPoint.idx;
            leftPoint.proportion = rightPoint.proportion;
            rightPoint.proportion = 1;
            if (L1ExistenceCheck(leftPoint,rightPoint,referencePoint, currentPosition, L1_distance, idxMax) > 10)
                leftPoint.proportion = 0;
                rightPoint.proportion = leftPoint.proportion + 0.1;
                leftPoint.idx = leftPoint.idx + 1;
                rightPoint.idx = leftPoint.idx;
            end
        else
            leftPoint.proportion = leftPoint.proportion + 0.1;
            rightPoint.proportion = leftPoint.proportion + 0.1;
        end
    end
    
    caseType = L1ExistenceCheck(leftPoint, rightPoint,referencePoint, currentPosition, L1_distance, idxMax);
    switch(caseType)
        case 1
            referencePoint = fzeroo(leftPoint, rightPoint, 1e-2,currentPosition, L1_distance);
        case 2
            vectorWay = wayPointGenerator1(rightPoint) - wayPointGenerator1(leftPoint);
            vectorPerpendicular = 1 / norm(vectorWay) / norm(vectorWay) * cross(vectorWay, cross(vectorWay, currentPosition - wayPointGenerator1(leftPoint))) + currentPosition;
            referencePoint = fzeroo(leftPoint, wayPointGenerator2(leftPoint, rightPoint, vectorPerpendicular), 1e-2,currentPosition, L1_distance);
            % disp('case 2');
        case 3
            vectorWay = wayPointGenerator1(rightPoint) - wayPointGenerator1(leftPoint);
            vectorPerpendicular = 1 / norm(vectorWay) / norm(vectorWay) * cross(vectorWay, cross(vectorWay, currentPosition - wayPointGenerator1(leftPoint))) + currentPosition;
            referencePoint = fzeroo(wayPointGenerator2(leftPoint, rightPoint, vectorPerpendicular), rightPoint, 1e-2,currentPosition, L1_distance);
            % disp('case 3');
        case 4
            leftPoint.idx = referencePoint.idx;
            leftPoint.proportion = referencePoint.proportion;
            rightPoint.idx = leftPoint.idx;
            rightPoint.proportion = leftPoint.proportion + 0.1;
            vectorWay = wayPointGenerator1(rightPoint) - wayPointGenerator1(leftPoint);
            vectorPerpendicular = 1 / norm(vectorWay) / norm(vectorWay) * cross(vectorWay, cross(vectorWay, currentPosition - wayPointGenerator1(leftPoint))) + currentPosition;
            perpendicularPoint = wayPointGenerator2(leftPoint, rightPoint, vectorPerpendicular);
            if (L1ExistenceCheck(leftPoint, rightPoint,referencePoint, currentPosition, L1_distance, idxMax) == 12)
                referencePoint = wayPointGenerator2(leftPoint, rightPoint, vectorPerpendicular);
            elseif (L1ExistenceCheck(leftPoint, rightPoint,referencePoint, currentPosition, L1_distance, idxMax) == 13 && perpendicularPoint.proportion < leftPoint.proportion)
                referencePoint.idx = leftPoint.idx;
                referencePoint.proportion = leftPoint.proportion;
            else
                referencePoint.idx = rightPoint.idx;
                referencePoint.proportion = rightPoint.proportion;
            end
    end
end

% 这是L1制导律部分
function [nx,ny,nz] = L1TrackingLaw(rP,currentPosition,currentVelocity)


    referencePoint = wayPointGenerator1(rP);

    % 这是L1矢量
    L1 = referencePoint - currentPosition;

    % 这是重力加速度矢量，坐标系为北东地(美标右手系)
    gravityAcceleraction = [0;0;9.81];

    % 这是航迹坐标系的基向量
    directPathX = 1 / norm(currentVelocity) * currentVelocity;
    directPathY = cross(gravityAcceleraction, directPathX);
    directPathY = 1 / norm(directPathY) * directPathY;
    directPathZ = cross(directPathX, directPathY);
    directPathZ = 1 / norm(directPathZ) * directPathZ;

    % 只有当L1 矢量和速度矢量不同相时，才会根据L1 控制律计算相应的指令信号
    if (norm(cross(L1, currentVelocity)) / norm(L1) / norm(currentVelocity) > 1e-2)
        VL1 = currentVelocity' * L1;
        costheta = VL1 / norm(currentVelocity) / norm(L1);
        sintheta = sqrt( 1 - costheta * costheta);


        % 这是径向单位矢量和圆弧运动的半径
        normR = norm(L1) / 2 / sintheta;
        directR = 1 / norm(cross(L1, currentVelocity)) * cross(L1, currentVelocity);
        directR = 1 / norm(currentVelocity) * cross(currentVelocity, directR);


        % 这是径向加速度矢量
        normAcceleraction = norm(currentVelocity) * norm(currentVelocity) / normR;
        resultantAcceleration = normAcceleraction * directR;

    else
        resultantAcceleration = [0;0;0];
    end

    % 这是飞行器的过载加速度矢量
        loadAcceleration = resultantAcceleration - gravityAcceleraction;

        % 这是过载加速度在航迹坐标系下的投影
        nx = loadAcceleration' * directPathX / 9.81;
        ny = loadAcceleration' * directPathY / 9.81;
        nz = - loadAcceleration' * directPathZ / 9.81;

end