clc;
clear;
% load('~/Desktop/FileForTrajectory/dataOfTrajectoryPoint.mat');
R = 100;
intenseAngle = .5;
L1_distance = 300;
initVgc = [60;0;0];
initPosition = [0;0;-3000];
pos = [0,300,300,350,450,650,700,300;
       0,50,800,50,800,50,800,50;
       -3000,-3000,-3500,-3000,-3500,-3000,-3500,-3000];
pos(1,:) = 4 * pos(1,:);
pos(2,:) = 4 * pos(2,:);
sizeData = size(pos,2);
num = 10;
pos1 = [];
for i = 1:sizeData - 1
pos1i = linspace(pos(1,i),pos(1,i+1),num);
pos2i = linspace(pos(2,i),pos(2,i+1),num);
pos3i = linspace(pos(3,i),pos(3,i+1),num);
posi = [pos1i;pos2i;pos3i];
pos1 = [pos1,posi(:,1:num-1)];
end
sizeData = num * (sizeData - 1) - sizeData + 2;
pos = [pos1,pos(:,end)];
filename = "~/Desktop/FileForL1/dataOfTrajectoryPointTest.mat";
plot3(pos(1,:),pos(2,:),pos(3,:),'kx-');
hold on;

%% 这是对单段替换逻辑进行测试的代码
% boundaryPointsPair = idSearchForIntenseTrace (59,R,pos);
% insertPoints = tracePointDerivation(pos(:,59), boundaryPointsPair,R,L1_distance);
% for j = boundaryPointsPair.leftPos + 1 : boundaryPointsPair.rightPos - 1
%     pos = pointErase (boundaryPointsPair.leftPos + 1 , pos);
% end
% pos = pointInsert (boundaryPointsPair.leftPos, insertPoints, pos);
[pos,sizeData] = preArrangeTrace(pos,R,L1_distance,intenseAngle,sizeData);
plot3(pos(1,:),pos(2,:),pos(3,:),'ro-');
axis equal;
xlabel('x/m','FontSize',24);
ylabel('y/m','FontSize',24);
zlabel('z/m','FontSize',24);
grid on;
save(filename,"pos","sizeData");
clear pos1i pos2i pos3i posi i num pos1 filename L1_distance R;

%%
% 该函数的主要功能是检测需要被替换的航迹点并将已知的新航迹点插入
function [pos,sizeData] = preArrangeTrace(pos,R,L1_distance,intenseAngle,sizeData)
    % idxRaw = [];
    i = 2;
    while i < size(pos,2)
        checkPoint = pos(:,i);
        leftAnglePoint = pos(:,i - 1);
        rightAnglePoint = pos(:,i + 1);
        vecLeftAngle = leftAnglePoint - checkPoint;
        vecRightAngle = rightAnglePoint - checkPoint;

        % 下面进行可能的尖点检测
        % 这里相对于原来的cpp代码有改动
        if vecLeftAngle' * vecRightAngle / norm(vecLeftAngle) / norm(vecRightAngle) >= cos(intenseAngle)
            % boundaryPointsPair 需要包含点的信息和点在列当中的坐标信息,采用结构体储存
            % 该结构体包含四个数据，leftPoint，rightPoint（点坐标），leftPos，rightPos（点的方位）
            boundaryPointsPair = idSearchForIntenseTrace (i,R,pos);
            leftAnglePoint = boundaryPointsPair.leftPoint;
            rightAnglePoint = boundaryPointsPair.rightPoint;
            vecLeftAngle = leftAnglePoint - checkPoint;
            vecRightAngle = rightAnglePoint - checkPoint;

            % 这是将路径点进行更改的函数
            % 同时要修改的还有相应的idx，一般认为从按照顺序的修改后的第一个原来的航迹点开始检索
            % 新的检索点的序号 i 为左边界点的序号添加后的点数（因为将中间路段的点消除了之后，算法向航迹内插入了个点）
            if  vecLeftAngle' * vecRightAngle / norm(vecLeftAngle) / norm(vecRightAngle) >= cos(intenseAngle)
                [insertPoints, insertNum] = tracePointDerivation(checkPoint, boundaryPointsPair,R,L1_distance);
                % 需要注意这里相对于原来的Cpp代码有改动
                for j = boundaryPointsPair.leftPos + 1 : boundaryPointsPair.rightPos - 1
                    pos = pointErase (boundaryPointsPair.leftPos + 1 , pos);
                    sizeData = sizeData - 1;
                end
                pos = pointInsert (boundaryPointsPair.leftPos, insertPoints, pos);
                sizeData = sizeData + insertNum;
                i = boundaryPointsPair.leftPos + size(insertPoints,2) + 1;
            else
                i = i + 1;
            end
        else
            i = i + 1;
        end
    end
end

% boundaryPointsPair 需要包含点的信息和点在列当中的坐标信息,采用结构体储存
% 该结构体包含四个元胞数据，leftPoint，rightPoint（点坐标），leftPos，rightPos（点的方位）
function boundaryPointsPair = idSearchForIntenseTrace (idx,R,pos)
    idx0 = idx;
    pointer = pos(:,idx);
    % int idxNum;
    while idx < size(pos,2) - 1
        if norm(pos(:,idx)- pointer) <= R
            idx = idx + 1;
        else
            break;
        end
    end
    boundaryPointsPair.rightPoint = pos(:,idx);
    boundaryPointsPair.rightPos = idx;
    idx = idx0;
    while idx > 0 
        if norm(pos(:,idx)- pointer) <= R
            idx = idx - 1;
        else 
            break;
        end
    end
    boundaryPointsPair.leftPoint = pos(:,idx);
    boundaryPointsPair.leftPos = idx;
end

% 该函数的主要功能是提供用于替换原有尖锐航迹的航迹点
function [insertPoints, insertNum] = tracePointDerivation(checkPoint, boundaryPointsPair,R,L1_distance)
    insertPoints = [];
    center = checkPoint;
    leftAnglePoint = boundaryPointsPair.leftPoint;
    rightAnglePoint = boundaryPointsPair.rightPoint;
    vecLeft = center - leftAnglePoint;
    vecRight = center -  rightAnglePoint;
    vecNormal = cross(vecLeft, vecRight);

    %% 这是新的代码逻辑，采用更加温和的方式对航迹进行重规划
    anglePhi = asin(norm(vecNormal) / norm(vecLeft) / norm(vecRight));
    vecNormal = vecNormal / norm(vecNormal);
    % 所有的坐标系都是右手系
    vecFundLeft = cross(vecLeft, vecNormal);
    % 这是重归化的凹凸路径上的点数，其中Concave 是凹路径上的点数，Protruding 是凸路径上的点数
    numOfPointsInConcave = 10;
    numOfPointsInProtruding = 20;
    insertNum = numOfPointsInConcave * 2 + numOfPointsInProtruding;

    % 计算凹航迹和凸航迹的基本旋转角
    radiusLeft = norm(vecLeft);     % 按照左边的边长来定义重规划的基本半径
    radiusRight = norm(vecRight);    % 按照右边的边长来定义重规划的基本半径
    addLeft = (radiusRight - radiusLeft * cos(anglePhi))/sin(anglePhi);     % 计算左边补齐线段的长度
    addRight = (radiusLeft - radiusRight * cos(anglePhi))/sin(anglePhi);    % 计算右边补齐线段的长度
    leftLine = radiusLeft + addLeft;
    rightLine = radiusRight + addRight;
    midLine = sqrt(leftLine^2 + rightLine ^2 - 2 * leftLine * rightLine  * cos( pi - anglePhi));
    radiusProtruding = (- (radiusLeft + radiusRight) + sqrt(2 * midLine^2 - (radiusLeft - radiusRight)^2))/2;
    sharpAngle = pi / 2;    % 按照新的算法，sharpAngle 是直角

    rotationAngleOfLeftConcavePart1 = acos((- leftLine^2 + rightLine^2 + midLine^2) / midLine / rightLine / 2);
    rotationAngleOfLeftConcavePart2 = asin((radiusRight + radiusProtruding) / midLine);
    rotationAngleOfLeftConcave = (rotationAngleOfLeftConcavePart1 + rotationAngleOfLeftConcavePart2) / numOfPointsInConcave;
    rotationAngleOfRightConcavePart1 = acos((- rightLine^2 + leftLine^2 + midLine^2) / midLine / leftLine / 2);
    rotationAngleOfRightConcavePart2 = asin((radiusLeft + radiusProtruding) / midLine);
    rotationAngleOfRightConcave = (rotationAngleOfRightConcavePart1 + rotationAngleOfRightConcavePart2) / numOfPointsInConcave;
    rotationAngleOfProtruding = (2 * pi - sharpAngle) / numOfPointsInProtruding;


    % 构造左边凹航迹的航迹点
    vecFund1 = vecFundLeft;
    vecFund2 = vecLeft;
    coordRotation = [1;0];
    centerOfRotation = leftAnglePoint - vecFundLeft;
    for i = 1:numOfPointsInConcave
        coordRotation = cR(coordRotation, rotationAngleOfLeftConcave);
        vecRotation = c2V(coordRotation, vecFund1, vecFund2);
        insertPoints = [insertPoints, centerOfRotation + vecRotation];
    end

    % 构造中央凸航迹的航迹点
    vecFund1 = - vecRotation / norm(vecRotation) * radiusProtruding;
    vecFund2 = cross(vecNormal , vecFund1);
    coordRotation = [1;0];
    centerOfRotation = centerOfRotation - vecFund1 + vecRotation;
    for i = 1:numOfPointsInProtruding
        coordRotation = cR(coordRotation, - rotationAngleOfProtruding);
        vecRotation = c2V(coordRotation, vecFund1, vecFund2);
        insertPoints = [insertPoints, centerOfRotation + vecRotation];
    end

    % 构造右端航迹的航迹点
    vecFund1 = vecRotation / norm(vecRotation) * radiusRight;
    vecFund2 = cross(vecNormal , vecFund1);
    coordRotation = [-1;0];
    centerOfRotation = centerOfRotation + vecFund1 + vecRotation;
    for i = 1:numOfPointsInConcave
        coordRotation = cR(coordRotation, rotationAngleOfRightConcave);
        vecRotation = c2V(coordRotation, vecFund1, vecFund2);
        insertPoints = [insertPoints, centerOfRotation + vecRotation];
    end

    % %% 下面的代码是此前（24/11/19之前）较为激烈的路径重规划逻辑，这里对该逻辑进行替换
    % vecPoint1 = cross(vecLeft, cross(vecLeft, vecRight));
    % vecPoint1 = R / norm(vecPoint1) * vecPoint1;
    % vecPoint3 = cross(cross(vecLeft, vecRight), vecRight);
    % vecPoint3 = R / norm(vecPoint3) * vecPoint3;
    % vecPoint2 = vecPoint1 + vecPoint3;
    % vecPoint2 = R / norm(vecPoint2) * vecPoint2;
    % point1 = center + vecPoint1;
    % point2 = center + vecPoint2;
    % point3 = center + vecPoint3;
    % insertPoints = [point1, point2, point3];
    % 
    % %下面对所得直线进行加密切分的代码，可以暂时不予添加
    % % num = 3;
    % % numOnSingaleSide = R / L1_distance * num;
    % % for i =1 : numOnSingaleSide - 1
    % %     vecPointLeft = point1 - leftAnglePoint;
    % %     vecPoint1 = point2 - point1;
    % %     vecPoint2 = point3 - point2;
    % %     vecPoint3 = rightAnglePoint - point3;
    % %     insertPoints.insert(insertPoints.begin() + i - 1, vP (wayPointGenerator (leftAnglePoint), vDVal(i / R * L1_distance / num, vecPointLeft)));
    % %     insertPoints.insert(insertPoints.begin() + 2 * i, vP(point1,vDVal(i / R * L1_distance / num, vecPoint1)));
    % %     insertPoints.insert(insertPoints.begin() + 3 * i + 1, vP(point2, vDVal(i / R * L1_distance / num, vecPoint2))); 
    % %     insertPoints.push_back(vP(point3, vDVal(i / R * L1_distance / num, vecPoint3)));
    % % end
end

function pos0 = pointErase(idx,pos)
    if idx ~=1 && idx ~= size(pos,2)
        pos0 = [pos(:,1:idx - 1),pos(:,idx + 1:end)];
    elseif idx == 1
        pos0 = pos(:,2:end);
    else
        pos0 = pos(:,1:end - 1);
    end
end

function pos0 = pointInsert(idx,pointToBeInserted,pos)
    if idx ~= size(pos,2)
        pos0 = [pos(:,1:idx),pointToBeInserted,pos(:,idx + 1:end)];
    else
        pos0 = [pos(:,1:end),pointToBeInserted];
    end
end

function coord1 = cR(coord,rotationAngle)
    coord1 = [cos(rotationAngle), - sin(rotationAngle);
               sin(rotationAngle), cos(rotationAngle)] * coord;
end

function vec = c2V(coord, vec1, vec2)
    vec = coord(1) * vec1 + coord(2) * vec2;
end