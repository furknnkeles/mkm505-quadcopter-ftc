# Model, Kod ve Sunum Hizalama Notları

Bu belge, yapılan doğrulama ve düzeltmelerin ardından [Quadcopter_Proje_Onerisi_20_Slayt (2).pdf](../Quadcopter_Proje_Onerisi_20_Slayt%20(2).pdf) ve [progress_presentation.pdf](../progress_presentation.pdf) sunumları ile gerçek kod/model (`sim/quad_ftc.slx`, `sim/*.m`, `sim/py/*.py`) arasında hizalanması gereken noktaları özetler.

## 1. Uygulanan Kod ve Model Düzeltmeleri

| # | Konu | Önceki Durum | Düzeltilmiş Durum |
|---|---|---|---|
| 1 | `P.alt.R` gürültü sızıntısı (`S3c_noise2`) | `P.alt.R`, `P.noise_scale` ile çarpılmış `P.sig_*` değerlerinden üretiliyordu (Parite+RLS ve EKF için kâhin gürültü bilgisi). | `P.alt.R` nominal (`noise_scale = 1`) değerlerden kurulur. `ftc_parity_design` `k_sigma = 7.0` (`n_on = 3`) ile 2× gürültüde yanlış alarm olmadan çalışır (`FA = 0`). |
| 2 | Çoklu EKF sanal sensör & başlatma | `jsel ~= 1` iken ham barometre geçiyordu (arızanın `S0`'dan iyi görünmesine neden oluyordu); tüm filtreler radar ile başlıyordu; `W = 25` sabitti. | Her zaman `y_corr(3) = x(1, jsel)` döndürülür; her filtre kendi sensörleriyle başlatılır (`EKF1`: radar, `EKF2`: baro, `EKF3`: baro+radar ort.); `P.ekf.W` dinamik olarak okunur (`MAX_W = 100`). |
| 3 | FTC'ye giren itki & açılar | `FTC`, doyum öncesi `dU` komutunu ve güncel adım `k` açılarını (`cos(φ_k)cos(θ_k)`) alıyordu. | `FTC`, mikser sonrası uygulanan `U_app - P.trim` değerini (`Unit Delay`) ve bir önceki adım açılarını (`c_prev`) kullanır. `pid_cascade` için `reset` portu eklendi. |
| 4 | SMO sınır tabakası | `eps = 0.30 m`, `nsub = 10` ile `sat(e_f/ε)` hiç doymuyordu ve `%1.0` kalıcı hata bırakıyordu (`-2 m` için `1.73 cm`). | `eps = 0.05 m`, `nsub = 30` (`k_sl·h = 0.200`, `bias_rel = %0.17`). `-2 m` hatası `0.68 cm`, rampa hatası `1.00 cm`'ye indi. |
| 5 | Simulink dallanma & hesaplama yükü | Tüm FTC ve kontrolcü dalları paralel çalışıp `Multiport Switch` ile seçiliyordu (FTC yok süresi FTC'den uzun görünüyordu). | `FTC` ve `Controller` alt sistemleri `Switch Case` + `Action Subsystem` + `Merge` yapısına geçirildi; seçilmeyen dallar çalışmaz. `run_all('simulink')` ısınma koşusu yapar. `tab_cost.tex` hem Simulink hem saf MATLAB döngüsü (`metrics_loop.csv`) sürelerini verir. |
| 6 | Ölçütler, `S4_man`, sıralama ve grafikler | `umax` roll/pitch/yaw için 2× büyüktü; `S4_man` hatası `z_ref`'e göre hesaplanıp `t_rec` ≈ 8–12 s veriyordu; `rank_configs` `-1 m` senaryosunu 5× sayıp eşitliklerde keyfi sıra veriyordu; `diagnostics_LQR.png` EKF grafiği boş ve lejandlar hatalıydı; `compare_bars_S2.png` etiketleri başlıkla çakışıyordu. | `umax = [4*F_max, F_max, F_max, 2*c_yaw*F_max]`; `false_alarm_dur` eklendi; `S4_man` hatası arızasız `S0_man` yörüngesine göre hesaplanır; 8 senaryo eşit ağırlıklı ve eşitlikte kesirli ortalama sıra kullanılır; tüm grafikler ve başlıklar düzeltildi. |

## 2. Sunum ve Nihai Raporda Güncellenmesi Gereken İfadeler

1. **Euler kinematiği (`plant_dynamics.m` vs. İlerleme Sunumu Slayt 7):** Kodda küçük açı yaklaşımıyla `η̇ = ω` kullanılmaktadır. Raporda bu sadeleştirme açıkça belirtilmelidir.
2. **`U2, U3` birimleri (`params_ftc.m` vs. İlerleme Sunumu Slayt 7–9, 15):** Slaytlarda `U2, U3` moment `[N·m]` olarak gösterilmişken, kodda kuvvet farkı `[N]` olarak tanımlanıp `plant_dynamics.m` ve `B` matrisinde `l = 0.17 m` ile çarpılmaktadır.
3. **EKF durum boyutu (Öneri Slayt 14 / İlerleme Slayt 24):** Kodda 2 durumlu veya 12 durumlu değil, kütle uyuşmazlığını izleyen **3 durumlu irtifa EKF'si** `[z, ż, 1/m]` uygulanmıştır.
4. **Parite + RLS artıklarının yapısı (Öneri Slayt 9 ve 12):** `zdot` ayrıştırıldığı için (`decouple_zdot = 1`) `max|W·H_u| ≈ 1.16e-18` olup artıklar 16 örnekli pencere ortalamalı doğrudan sensör farklarıdır (`z_b - z_r`, `z_b - z_g`, `z_r - z_g`). Model/kütle hatasından tamamen bağımsız olma avantajı bu şekilde doğru ifade edilmelidir.
5. **SMO `x_hat(2)` ve ivme girişi:** `L(1,2) = 1` tamamlayıcı filtre yapısı nedeniyle `x̂(2)` ve `B_s·a` terimi `ẑ` ve arıza yeniden oluşturma yolundan ayrışıktır; bu sayede kütle uyuşmazlığı `f̂` kestirimine sızmaz.
6. **Sensör örnekleme hızları (Öneri Slayt 16):** Mevcut simülasyonda barometre, radar ve GPS tümüyle `100 Hz` (`Ts = 0.01 s`) hızında örneklenmektedir; çoklu hız (ör. 5–10 Hz GPS) varsayım olarak ayrıca tartışılmalıdır.
7. **PID vs. LQR karşılaştırma adaleti:**
   - `pid_cascade.m` düşey ivmeyi `a_lim(3) = 6.0 m/s²` (`U1 <= 7.59 N`) ile sınırlar; `lqr_cascade.m`'de düşey ivme sınırı yoktur (`9.2–11.8 N`).
   - `S3d_mass` (+%10 kütle) senaryosunda PID integral etkisi sayesinde sıfır kalıcı hataya dönerken, LQR integral terimi olmadığı için ~10 cm kalıcı hatada kalır.
   - `pid_cascade.m` türev terimini ayrı `zdot` ölçümünden aldığı için barometre basamak arızasında türev darbesi oluşmaz.
8. **Çoklu EKF'nin `RMSE_z` ve `J_u` avantajı:** EKF, ham barometre ölçümü (`σ = 0.03 m`) yerine Kalman filtreli sanal irtifa kestirimi döndürdüğünden, hem `S0` hem arıza senaryolarında gürültü seviyesi Parite+RLS ve SMO'ya göre daha düşüktür.
9. **Simulink vs. saf MATLAB hesaplama süresi:** Simulink `sim()` çağrısı başına sabit ~0.34 s başlatma/kapatma maliyeti ekler; algoritmik karmaşıklık karşılaştırması için `metrics_loop.csv` süreleri esas alınmalıdır (`FTC yok`: `0.045 s`, `Parite+RLS`: `0.096 s`, `SMO`: `0.166 s`, `Çoklu EKF`: `0.180 s`).
