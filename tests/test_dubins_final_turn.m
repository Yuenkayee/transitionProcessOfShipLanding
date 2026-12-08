function tests = test_dubins_final_turn
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root=fileparts(fileparts(mfilename('fullpath')));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'matlab','interface')));
end

function testShortFinalTurnAndMovingEndpoint(testCase)
% Formal case 1408 missed the capture window with the original short arc.
[position,velocity,ship]=entryState(201.690958,-60);
baseline=dubins_plan(position,velocity,ship,150,300,false);
[plan,arrival]=dubins_plan(position,velocity,ship,150,300,false,4);
verifyLessThan(testCase,baseline(14)/baseline(7),4);
verifyGreaterThan(testCase,plan(14)/plan(7),4);
verifyEqual(testCase,abs(plan(11)),1);
verifyArrival(testCase,plan,arrival,ship);
end

function testAlreadyAdmissibleRoute(testCase)
[position,velocity,ship]=entryState(120,0);
[original,t]=dubins_plan(position,velocity,ship,150,300,false,0);
[plan,arrival]=dubins_plan(position,velocity,ship,150,300,false,4);
verifyGreaterThan(testCase,original(14)/original(7),4);
verifyEqual(testCase,plan,original);
verifyEqual(testCase,arrival,t);
end

function testCollinearApproachStillEndsInAnArc(testCase)
for ship=[0,30*1852/3600]
    [plan,arrival]=dubins_plan([-1852;0;-75],[100*1852/3600;0;0],ship,150,300,false,4);
    verifyEqual(testCase,abs(plan(11)),1);
    verifyGreaterThan(testCase,plan(14)/plan(7),4);
    verifyArrival(testCase,plan,arrival,ship);
end
end

function testOneRevolutionExactlyAtTheThreshold(testCase)
speed=50;
radius=4*speed/(2*pi);
[plan,arrival]=dubins_plan([-1852;0;-75],[speed;0;0],0,150,radius,false,4);
verifyGreaterThan(testCase,plan(14)/speed,4);
verifyArrival(testCase,plan,arrival,0);
end

function verifyArrival(testCase,plan,arrival,ship)
[p,~,chi]=dubins_reference(plan,arrival);
verifyLessThan(testCase,norm(p(1:2)-[ship*arrival-150;0]),1e-5);
verifyLessThan(testCase,abs(atan2(sin(chi),cos(chi))),1e-8);
entry=dubins_reference(plan,plan(6));
verifyEqual(testCase,p(3),entry(3),'AbsTol',1e-10);
end

function [p,v,ship]=entryState(bearing,offset)
ship=30*1852/3600;
speed=100*1852/3600;
direction=deg2rad(bearing+180+offset);
p=[1852*cosd(bearing);1852*sind(bearing);-75];
v=[sqrt(speed^2-.75^2)*[cos(direction);sin(direction)];.75];
end
