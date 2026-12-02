function transition_init(mdl)
% Prepare one sortie in the model workspace before the first guidance sample.
workspace = get_param(mdl,'ModelWorkspace');
caseNumber = str2double(get_param([mdl '/Flight plan'],'Sortie'));
cases = [-20 50; 8 75; 24 100];  % horizontal bearing (deg), altitude (m)
bearing = deg2rad(cases(caseNumber,1));
altitude = cases(caseNumber,2);
horizontal = sqrt(1852^2 - altitude^2);
start = [horizontal*cos(bearing); horizontal*sin(bearing); -altitude];
speed = 100 * 1852/3600;
planned = constructPlan(start,speed,30*1852/3600,50,500,150,50);
reference = smoothCorners(planned,300,0.5);
firstLeg = reference(:,2) - reference(:,1);
velocity = speed * firstLeg / norm(firstLeg);

inner = fileparts(fileparts(get_param(mdl,'FileName')));
params = load(fullfile(inner,'datas','landingParam.mat'));
params.euler_0(3) = atan2(velocity(2),velocity(1));
toBody = nedVelToBody;
perturbation = zeros(9,1);
% Normal-speed branch inside HELI_CONT: scale knots by 0.3 before trim.
perturbation([1 5 2]) = toBody(velocity*(3600/1852)*0.3*0.514444,params.euler_0) - params.V_0;
names = fieldnames(params);
for i = 1:numel(names)
    assignin(workspace,names{i},params.(names{i}));
end
assignin(workspace,'plannedNED',planned);
assignin(workspace,'referenceNED',reference);
assignin(workspace,'initialPosition',start+[0;12;-3]);
assignin(workspace,'initialVelocity',velocity);
assignin(workspace,'initialPerturbation',perturbation);
assignin(workspace,'commandSpeed',speed);
end

function points = constructPlan(start,speed,shipSpeed,height,d1,d2,spacing)
% Ship starts at the NED origin, steaming north. Intercept its moving offset.
offset = [-d1;0;-height] - start;
factor = (speed-shipSpeed)*(speed+shipSpeed);
projection = shipSpeed*offset(1);
root = sqrt(projection^2 + factor*dot(offset,offset));
if projection < 0
    time = dot(offset,offset)/(root-projection);
else
    time = (projection+root)/factor;
end
corner = [shipSpeed*time-d1;0;-height];
endpoint = corner + [speed*(d1-d2)/(speed-shipSpeed);0;0];
points = [start, segmentEndPoints(start,corner,spacing), segmentEndPoints(corner,endpoint,spacing)];
end

function points = segmentEndPoints(a,b,spacing)
len = norm(b-a);
low = max(1,floor(len/spacing));
count = low + (abs(len/(low+1)-spacing) < abs(len/low-spacing));
points = a + (b-a)*((1:count)/count);
points(:,end) = b;
end

function points = smoothCorners(points,radius,threshold)
% Include points on the detection sphere despite subtraction/rotation roundoff.
radiusLimit = radius + 8*eps(max([radius;abs(points(:))]));
i = 2;
while i < size(points,2)
    center = points(:,i);
    left = i-1;
    right = i+1;
    if interiorAngle(points(:,left)-center,points(:,right)-center) <= threshold
        while left > 1 && norm(points(:,left)-center) <= radiusLimit
            left = left-1;
        end
        while right < size(points,2)-1 && norm(points(:,right)-center) <= radiusLimit
            right = right+1;
        end
        if interiorAngle(points(:,left)-center,points(:,right)-center) <= threshold
            arc = cornerArcs(points(:,left),center,points(:,right));
            if norm(arc(:,end)-points(:,right)) < 1e-7
                arc(:,end) = [];
            end
            points = [points(:,1:left), arc, points(:,right:end)]; %#ok<AGROW>
            i = left + size(arc,2) + 1;
            continue
        end
    end
    i = i+1;
end
end

function angle = interiorAngle(a,b)
angle = atan2(norm(cross(a,b)),dot(a,b));
end

function points = cornerArcs(left,corner,right)
incoming = corner-left;
reverse = corner-right;
l = norm(incoming);
r = norm(reverse);
normal = cross(incoming,reverse);
s = norm(normal)/(l*r);
assert(s >= 1e-10,'A collinear reversal has no unique turning plane.');
normal = normal/norm(normal);
c = sqrt(max(0,1-s^2));
leftLine = l + (r-l*c)/s;
rightLine = r + (l-r*c)/s;
mid = sqrt(leftLine^2 + rightLine^2 + 2*leftLine*rightLine*c);
outer = (sqrt(2*mid^2-(l-r)^2)-l-r)/2;
clip = @(x) max(-1,min(1,x));
sweep = @(near,far,rad) acos(clip((far^2+mid^2-near^2)/(2*mid*far))) + asin(clip((rad+outer)/mid));
basis = cross(incoming,normal);
origin = left-basis;
first = arcPoints(origin,basis,incoming,sweep(leftLine,rightLine,r),10);
radial = first(:,end)-origin;
basis = -outer*radial/norm(radial);
origin = first(:,end)-basis;
middle = arcPoints(origin,basis,cross(normal,basis),-1.5*pi,20);
radial = middle(:,end)-origin;
basis = -r*radial/norm(radial);
origin = middle(:,end)-basis;
last = arcPoints(origin,basis,cross(normal,basis),sweep(rightLine,leftLine,l),10);
points = [first middle last];
end

function points = arcPoints(origin,basis,tangent,sweep,count)
angle = sweep*(1:count)/count;
points = origin + basis*cos(angle) + tangent*sin(angle);
end
