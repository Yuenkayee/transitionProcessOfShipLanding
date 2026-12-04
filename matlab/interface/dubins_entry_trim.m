function initial=dubins_entry_trim(p,v)
% Native NED velocity in m/s, with yaw fixed at the measured trim yaw.
downKnots=min(max(v(3)/0.514444,0),10);
if downKnots<=5
    fraction=downKnots/5;
    A=p.A_0*(1-fraction)+p.A_5*fraction;
    B=p.B_0*(1-fraction)+p.B_5*fraction;
else
    fraction=(downKnots-5)/5;
    A=p.A_5*(1-fraction)+p.A_10*fraction;
    B=p.B_5*(1-fraction)+p.B_10*fraction;
end
z=dubins_equilibrium(p,null([A B]),v,optimoptions('fsolve','Display','off','FunctionTolerance',1e-14));
initial=z(1:9);
end

