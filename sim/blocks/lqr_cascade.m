function dU = lqr_cascade(ref, y, P)
%LQR_CASCADE  Eski modeldeki kaskat LQR (outer_lqr + inner_lqr) ile ayni.
g = P.g;
e_out = ref(1:6) - y(1:6);
a = P.K_outer * e_out;                  % [ax; ay; az] dunya ekseni
dU1 = a(3) * P.m_nom;
psi = y(9);
ax_b =  a(1)*cos(psi) + a(2)*sin(psi);
ay_b = -a(1)*sin(psi) + a(2)*cos(psi);
theta_d = min(max( ax_b/g, -P.max_angle), P.max_angle);
phi_d   = min(max(-ay_b/g, -P.max_angle), P.max_angle);
x_in_ref = [phi_d; theta_d; ref(9); 0; 0; 0];
tau = P.K_inner * (x_in_ref - y(7:12));
dU = [dU1; tau];
end
