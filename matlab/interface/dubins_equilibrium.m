function z=dubins_equilibrium(p,basis,v,options)
residual=@(z)[output(p,z(1:9))-v;z(9)];
w=fsolve(@(w)residual(basis*w),zeros(4,1),options);
z=basis*w;
if norm(residual(z))>=1e-6
    % Seed off-trim cases with the requested body velocity and raw yaw.
    velocityAndYaw=basis([1 5 2 9],:);
    guess=velocityAndYaw\[dubins_body_rotation(p.euler_0).'*v-p.V_0;0];
    options.OptimalityTolerance=1e-13;
    options.StepTolerance=1e-13;
    w=fsolve(@(w)residual(basis*w),guess,options);
    z=basis*w;
end
assert(norm(residual(z))<1e-6,'Unable to trim the LPV plant at the requested ground speed.');
end

function v=output(p,x)
v=dubins_body_rotation(p.euler_0+x([8 4 9]))*(p.V_0+x([1 5 2]));
end
