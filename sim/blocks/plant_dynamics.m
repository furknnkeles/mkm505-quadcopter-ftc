function Xdot = plant_dynamics(X, U, P)
%PLANT_DYNAMICS  Dogrusal olmayan 6 SD quadrotor dinamigi (eski modeldeki kodla ayni).
%   X = [x y z vx vy vz phi theta psi phid thetad psid]',  U = uygulanan [U1..U4]
%   Gercek kutle P.m_true kullanilir (model uyusmazligi senaryosu icin).
m = P.m_true; l = P.l; Ixx = P.Ixx; Iyy = P.Iyy; Izz = P.Izz; g = P.g;
phi = X(7); theta = X(8); psi = X(9);
phid = X(10); thetad = X(11); psid = X(12);
U1 = U(1); U2 = U(2); U3 = U(3); U4 = U(4);

Xdot = zeros(12,1);
Xdot(1:3) = X(4:6);
Xdot(4) = (cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi)) * U1/m;
Xdot(5) = (cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi)) * U1/m;
Xdot(6) = -g + cos(phi)*cos(theta) * U1/m;
Xdot(7:9) = X(10:12);
Xdot(10) = thetad*psid*(Iyy - Izz)/Ixx + (l/Ixx)*U2;
Xdot(11) = phid*psid*(Izz - Ixx)/Iyy + (l/Iyy)*U3;
Xdot(12) = phid*thetad*(Ixx - Iyy)/Izz + (1/Izz)*U4;
end
