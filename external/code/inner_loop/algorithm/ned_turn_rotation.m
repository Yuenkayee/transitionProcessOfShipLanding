function R = ned_turn_rotation(euler)
% ZYX body-to-NED rotation, Euler angles in radians.
r=euler(1); t=euler(2); h=euler(3);
cr=cos(r); sr=sin(r); ct=cos(t); st=sin(t); ch=cos(h); sh=sin(h);
R=[ch*ct, ch*st*sr-sh*cr, ch*st*cr+sh*sr; ...
   sh*ct, sh*st*sr+ch*cr, sh*st*cr-ch*sr; -st, ct*sr, ct*cr];
end
