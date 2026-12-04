function M = ned_turn_regulator(p)
% Map a requested state derivative, three local velocities and yaw to a
% steady state and four trim inputs. Use the original level-flight plant.
C=zeros(4,9);
C(1:3,[1 5 2])=ned_turn_rotation(p.euler_0);
for k=1:2
    d=zeros(3,1); d(k)=1e-6;
    Rdiff=ned_turn_rotation(p.euler_0+d)-ned_turn_rotation(p.euler_0-d);
    index=[8 4];
    C(1:3,index(k))=Rdiff*p.V_0/(2e-6);
end
% Horizontal velocity is expressed in axes rotating with heading.
C(4,9)=1;
M=[p.A_0 p.B_0; C zeros(4)]\eye(13);
end
