"""Kaskat PID (ctrl_type = 2) -- sim/blocks/pid_cascade.m ile birebir ayni matematik.

Dis dongu (x, y, z):  e_p = ref_p - y_p,  e_v = ref_v - y_v
    d   <- d + Ts*wf_pos*(e_v - d)          (olculen hiz hatasindan filtreli turev)
    a   =  Kp*e_p + I + Kd*d
    a_s =  clip(a, +-a_lim)
    I   <- I + Ts*(Ki*e_p + Kaw*(a_s - a))  (back-calculation anti-windup)
Esleme (LQR ile ayni): dU1 = a_z*m_nom, psi ile govdeye dondur, theta_d/phi_d.
Ic dongu (phi, theta, psi): ayni yapi, e_w = 0 - omega, wf_att, tau_lim.
"""
import numpy as np


class PID:
    def reset(self, P):
        self.I_pos = np.zeros(3)
        self.d_pos = np.zeros(3)
        self.I_att = np.zeros(3)
        self.d_att = np.zeros(3)

    def step(self, ref, y, P):
        G = P['pid']
        Ts, g = P['Ts'], P['g']
        # ---- dis dongu
        e_p = ref[0:3] - y[0:3]
        e_v = ref[3:6] - y[3:6]
        self.d_pos = self.d_pos + Ts * G['wf_pos'] * (e_v - self.d_pos)
        a_cmd = G['Kp_pos'] * e_p + self.I_pos + G['Kd_pos'] * self.d_pos
        a = np.minimum(np.maximum(a_cmd, -G['a_lim']), G['a_lim'])
        self.I_pos = self.I_pos + Ts * (G['Ki_pos'] * e_p + G['Kaw_pos'] * (a - a_cmd))
        dU1 = a[2] * P['m_nom']
        psi = y[8]
        ax_b = a[0] * np.cos(psi) + a[1] * np.sin(psi)
        ay_b = -a[0] * np.sin(psi) + a[1] * np.cos(psi)
        th_d = min(max(ax_b / g, -P['max_angle']), P['max_angle'])
        ph_d = min(max(-ay_b / g, -P['max_angle']), P['max_angle'])
        # ---- ic dongu
        eta_ref = np.array([ph_d, th_d, ref[8]])
        e_eta = eta_ref - y[6:9]
        e_w = -y[9:12]
        self.d_att = self.d_att + Ts * G['wf_att'] * (e_w - self.d_att)
        tau_cmd = G['Kp_att'] * e_eta + self.I_att + G['Kd_att'] * self.d_att
        tau = np.minimum(np.maximum(tau_cmd, -G['tau_lim']), G['tau_lim'])
        self.I_att = self.I_att + Ts * (G['Ki_att'] * e_eta + G['Kaw_att'] * (tau - tau_cmd))
        return np.concatenate([[dU1], tau])
