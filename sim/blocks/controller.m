function [U, dU] = controller(ref, y, P)
%CONTROLLER  Kaskat ucus kontrolcusu.  P.ctrl_type: 1 = LQR, 2 = PID.
%   ref, y : 12x1 (y = FTC'den gelen duzeltilmis olcum)
%   U      : toplam komut [U1..U4] (trim dahil),  dU = U - trim
if P.ctrl_type == 2
    dU = pid_cascade(ref, y, P);
else
    dU = lqr_cascade(ref, y, P);
end
U = P.trim + dU;
end
