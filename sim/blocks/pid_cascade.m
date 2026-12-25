function dU = pid_cascade(ref, y, P, reset)
%PID_CASCADE  Kaskat PID kontrolcu (ctrl_type = 2). sim/py/pid.py ile birebir ayni.
%   ref, y : 12x1 [x y z vx vy vz phi theta psi p q r]  (y = FTC duzeltilmis olcum)
%   dU     : 4x1  [dU1; tau] , U = trim + dU
%   reset  : (opsiyonel) 1 -> persistent durumlari sifirla (t = 0)
%
%   Dis dongu (x,y,z):  e_p = ref_p - y_p ,  e_v = ref_v - y_v
%       d   <- d + Ts*wf_pos*(e_v - d)        olculen hiz hatasindan filtreli turev
%       a   =  Kp*e_p + I + Kd*d ,   a_s = sat(a, a_lim)
%       I   <- I + Ts*(Ki*e_p + Kaw*(a_s - a))    back-calculation anti-windup
%   Esleme (lqr_cascade ile ayni): dU1 = a_z*m_nom, psi ile govdeye dondurme,
%       theta_d = sat(ax_b/g), phi_d = sat(-ay_b/g)
%   Ic dongu (phi,theta,psi): ayni yapi, e_w = 0 - omega, wf_att, tau_lim.
%
%   Kalici durumlar ilk cagride (isempty) veya reset > 0.5 iken sifirlanir;
%   sim_loop.m her kosudan once 'clear pid_cascade' cagirir. Simulink uyumludur.
%#codegen
if nargin < 4, reset = 0; end
persistent I_pos d_pos I_att d_att
if isempty(I_pos) || reset > 0.5
    I_pos = zeros(3,1); d_pos = zeros(3,1);
    I_att = zeros(3,1); d_att = zeros(3,1);
end
G  = P.pid;
Ts = P.Ts; g = P.g;

% ---- dis dongu (konum -> ivme komutu)
e_p = ref(1:3) - y(1:3);
e_v = ref(4:6) - y(4:6);
d_pos = d_pos + Ts*G.wf_pos*(e_v - d_pos);
a_cmd = G.Kp_pos.*e_p + I_pos + G.Kd_pos.*d_pos;
a = min(max(a_cmd, -G.a_lim), G.a_lim);
I_pos = I_pos + Ts*(G.Ki_pos.*e_p + G.Kaw_pos.*(a - a_cmd));

dU1 = a(3)*P.m_nom;
psi = y(9);
ax_b =  a(1)*cos(psi) + a(2)*sin(psi);
ay_b = -a(1)*sin(psi) + a(2)*cos(psi);
theta_d = min(max( ax_b/g, -P.max_angle), P.max_angle);
phi_d   = min(max(-ay_b/g, -P.max_angle), P.max_angle);

% ---- ic dongu (aci -> moment)
eta_ref = [phi_d; theta_d; ref(9)];
e_eta = eta_ref - y(7:9);
e_w   = -y(10:12);
d_att = d_att + Ts*G.wf_att*(e_w - d_att);
tau_cmd = G.Kp_att.*e_eta + I_att + G.Kd_att.*d_att;
tau = min(max(tau_cmd, -G.tau_lim), G.tau_lim);
I_att = I_att + Ts*(G.Ki_att.*e_eta + G.Kaw_att.*(tau - tau_cmd));

dU = [dU1; tau];
end
