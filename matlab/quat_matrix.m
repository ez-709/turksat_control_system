function R=quat_matrix(q)
q=q(:);
q=q/norm(q);v=q(2:4);S=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
R=(q(1)^2-dot(v,v))*eye(3)+2*(v*v')+2*q(1)*S;
end
