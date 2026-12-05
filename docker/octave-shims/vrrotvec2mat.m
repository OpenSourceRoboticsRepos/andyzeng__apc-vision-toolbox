function R = vrrotvec2mat(r)
% Octave shim: axis-angle [x y z angle] -> 3x3 rotation matrix (Rodrigues).
a = r(1:3) / norm(r(1:3)); th = r(4);
K = [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
R = eye(3) + sin(th)*K + (1-cos(th))*K*K;
end
