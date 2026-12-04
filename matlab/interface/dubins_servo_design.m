function [schedule,initial] = dubins_servo_design(p,velocity)
% Operating points and LQI gains of the existing nine-state LPV plant.
% Each column covers one ground course. Raw trim yaw is held throughout.
% The legacy knot output multiplies the body's NED speed by this factor.
portScale=3.333*(1852/3600)/0.514444;
speed=norm(velocity)/portScale;
persistent cachedSpeed cachedPlant cachedSchedule
plant={p.A_0,p.B_0,p.V_0,p.euler_0};
if isempty(cachedSpeed) || speed~=cachedSpeed || ~isequal(plant,cachedPlant)
    angles=linspace(-pi,pi,73);
    % Rows 1:13 store the steady state and four trim inputs. The next 48
    % store the 4-by-12 LQI gain, then 13 state/input derivatives for turns.
    table=zeros(13+4*12+13,numel(angles));
    opt=optimoptions('fsolve','Display','off','FunctionTolerance',1e-14,'StepTolerance',1e-12);
    basis=null([p.A_0 p.B_0]);
    obs=zeros(3,9,numel(angles));
    for k=1:numel(angles)
        goal=speed*[cos(angles(k));sin(angles(k));0];
        z=dubins_equilibrium(p,basis,goal,opt);
        x=z(1:9); table(1:13,k)=z;
        C=zeros(3,9);
        for j=[1 5 2 8 4 9]
            dx=zeros(9,1); dx(j)=1e-5;
            C(:,j)=(output(p,x+dx)-output(p,x-dx))/(2e-5);
        end
        obs(:,:,k)=C;
        A=[p.A_0 zeros(9,3); C zeros(3)];
        B=[p.B_0;zeros(3,4)];
        % Weight velocity, accumulated velocity error, yaw and angular motion.
        Q=blkdiag(C.'*C*3+diag([.1 .1 1 2 .1 1 1 2 8]),eye(3)*1.5);
        K=lqr(A,B,Q,eye(4));
        table(14:61,k)=K(:);
    end
    for k=1:numel(angles)-1
        right=mod(k,numel(angles)-1)+1;
        left=mod(k-2,numel(angles)-1)+1;
        derivative=(table(1:9,right)-table(1:9,left))/(2*(angles(2)-angles(1)));
        yaw=[zeros(1,8) 1];
        regulator=[p.A_0 p.B_0; obs(:,:,k) zeros(3,4);yaw zeros(1,4)];
        table(62:74,k)=regulator\[derivative;zeros(4,1)];
    end
    table(:,end)=table(:,1);
    cachedSchedule=table; cachedSpeed=speed; cachedPlant=plant;
end
schedule=cachedSchedule;
initial=dubins_entry_trim(p,velocity/portScale);
end

function v=output(p,x)
v=dubins_body_rotation(p.euler_0+x([8 4 9]))*(p.V_0+x([1 5 2]));
end
