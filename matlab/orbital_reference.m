function reference=orbital_reference(orbit_state,p)
orbit_state=orbit_state(:);
r=orbit_state(1:3);
v=orbit_state(4:6);
H=cross(r,v);

% Оси ОСК в ИСК: X к Земле, Z по нормали к орбите.
x_orb=-r/norm(r);
z_orb=H/norm(H);
y_orb=cross(z_orb,x_orb);
R=[x_orb y_orb z_orb];

offset=rpy_quaternion(p.target.rpy_offset);
q=quat_product(rotation_quaternion(R),offset);
radius_squared=dot(r,r);
omega=H/radius_squared;
alpha=-2*dot(r,v)/radius_squared*omega;
reference=[q;omega;alpha];
end
