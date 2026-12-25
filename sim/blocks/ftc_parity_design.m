function par = ftc_parity_design(P)
%FTC_PARITY_DESIGN  Parite uzayi + RLS (ftc_type = 1) cevrim disi tasarimi.
%   Irtifa alt sistemi x = [z; zdot], olcum y_a = [z_b; z_r; z_g; zdot], pencere s = 15:
%     Y_k = H_o x_{k-s} + H_u U_k + sum_j V_j F_j + N,   U_k = [a_{k-s}; ...; a_{k-1}]
%   Y_k: 4(s+1)x1 (zaman sirasi k-s..k, her zamanda [z_b z_r z_g zdot]).
%   Yapilandirilmis artiklar r_i = W_i (Y_k - H_u U_k):
%     r_br : W H_o = 0, W V_gps = 0, W V_zdot = 0, W V_b 1 = 1   (GPS arizasina duyarsiz)
%     r_bg : W H_o = 0, W V_rad = 0, W V_zdot = 0, W V_b 1 = 1   (radar arizasina duyarsiz)
%     r_rg : W H_o = 0, W V_b   = 0, W V_zdot = 0, W V_r 1 = 1   (baro arizasina duyarsiz)
%   W_i, kisitlarin sol sifir uzayinda (N) sabit bias'a duyarlilik / gurultu std oranini
%   maksimize eder (genellestirilmis Rayleigh): a = (N Rs N')^-1 N v,  W = a'N / (a'N v).
%   zdot kanali da ayrildi: optimum zaten zdot'u kullanmiyor (agirlik ~1e-14, sigma ayni),
%   ayirinca W H_u = 0 olur -> artik model/kutle hatasina ve girise tamamen duyarsiz.
%   Sonuc: r_br = pencere ortalamasi (z_b - z_r), r_bg = ort.(z_b - z_g), r_rg = ort.(z_r - z_g).
%   Yalitim tablosu: baro arizasi <=> F_br & F_bg & ~F_rg.
%   Python ikizi: sim/py/ftc_parity.py (ayni matematik).

s = 15;                 % pencere (oneri sunumu)
k_sigma = 7.0;          % esik = k_sigma * sigma_r_nom (2x gurultude 3.5*sigma_true, FA=0)
lam = 0.90;             % RLS unutma faktoru (etkin bellek ~10 ornek; rampa izleme)
n_on = 3;               % kanal bayragi icin ardisik esik asimi
n_off = 20;             % bayrak dusurme icin ardisik (|r| < gamma_off) ornek
off_ratio = 0.6;        % histerezis: gamma_off = 0.6 gamma

Ad = P.alt.Ad; Bd = P.alt.Bd(:); C = P.alt.C; R = P.alt.R;
p = size(C,1); n = size(C,2); L = s + 1;

%% H_o, H_u (D = 0)
Ho = zeros(p*L, n); Hu = zeros(p*L, s);
for i = 0:L-1
    Ho(p*i+1:p*(i+1), :) = C * Ad^i;
    for j = 0:i-1                                   % a_{k-s+j}, j < i
        Hu(p*i+1:p*(i+1), j+1) = C * Ad^(i-1-j) * Bd;
    end
end

%% Ariza yon matrisleri (kanal c'nin penceredeki tum ornekleri)
V = zeros(p*L, L, p);
for c = 1:p
    for i = 0:L-1
        V(p*i+c, i+1, c) = 1;
    end
end
one = ones(L,1);
Rs = kron(eye(L), R);

%% Artik tasarimi: [dislanan sensor, duyarli sensor]
spec = [3 1;      % r_br : GPS dislanir, baro'ya duyarli
        2 1;      % r_bg : radar dislanir, baro'ya duyarli
        1 2];     % r_rg : baro dislanir, radar'a duyarli
W = zeros(3, p*L);
for i = 1:3
    M = [Ho, V(:,:,spec(i,1)), V(:,:,4)];
    N = left_null(M);
    v = V(:,:,spec(i,2)) * one;
    a = (N*Rs*N') \ (N*v);
    w = a' * N;
    W(i,:) = w / (w*v);
end

Sig = W * Rs * W';
sig_r = sqrt(diag(Sig));
h = zeros(3,3);                                     % satir: artik, sutun: [b r g]
for i = 1:3
    for c = 1:3
        h(i,c) = W(i,:) * V(:,:,c) * one;
    end
end
gamma = k_sigma * sig_r;
hb = h(1:2,1);

%% Cikti yapisi (sabit boyutlu sayisal alanlar)
par.s = s; par.L = L; par.p = p;
par.W = W;                         % 3 x 4(s+1)
par.WHu = W * Hu;                  % 3 x s  (onceden hesaplandi; zdot ayrildigi icin ~0)
par.Sig = Sig; par.sig_r = sig_r; par.h = h;
par.k_sigma = k_sigma;
par.gamma = gamma; par.gamma_off = off_ratio * gamma;
par.n_on = n_on; par.n_off = n_off;
par.phi = hb;                      % RLS regresoru [h_br; h_bg]
par.Rrls = Sig(1:2,1:2);           % [r_br; r_bg] kovaryansi (tam 2x2)
par.lam = lam;
par.p0 = 1e4 * Sig(1,1);           % RLS kovaryans baslangici / alarm aninda yeniden
par.rls_reset = 1;
par.mdf50 = max(gamma(1:2) ./ abs(hb));                    % analitik MDF (%50 tespit)
par.mdf99 = max((gamma(1:2) + 2.326*sig_r(1:2)) ./ abs(hb)); % %99 tespit
par.decouple_zdot = 1;
end

function N = left_null(M)
% W*M = 0 olan satirlarin ortonormal tabani (SVD; Python ikizindeki _left_null ile ayni)
[~, S, Vv] = svd(M');
sv = diag(S);
r = sum(sv > 1e-9 * sv(1));
N = Vv(:, r+1:end)';
end
