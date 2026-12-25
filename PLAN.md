# Nihai Proje Planı: Quadcopter için Arıza Toleranslı İrtifa Kontrolü

Bu plan projenin son halini tanımlar: 2 kontrolcü (PID, LQR) × 3 FTC yöntemi (Parite+RLS, Çoklu EKF, SMO) = 6 konfigürasyon. Ayrıca iki FTC'siz referans durumu var. Bunlar ortak model, ortak arıza, ortak gürültü ve ortak ölçütlerle karşılaştırılır.

## 0. Neden yeni bir model (ve eski model ne oluyor)
- `quadrotor_model_24b.slx` ve `startup_script.m` **değiştirilmeden** kalır. İlerleme sunumundaki sonuçlar bu dosyalardan üretilmişti.
- Eski modelde iki temel eksik var. İkisi de sabit bias'ın parite uzayında görünmemesinden kaynaklanıyor:
  1. **Gözlenebilirlik:** C = I₁₂ ve z saf integratör. Barometredeki sabit (veya rampa) bias H_o'nun görüntü uzayında kalıyor, artıkta kalıcı iz bırakmıyor. Kalıcı tespit, Çoklu EKF ve SMO için **bağımsız irtifa ölçümleri** gerekiyor: radar altimetre ve GPS. Öneri sunumunda bunlar zaten vardı.
  2. **Otomatik test:** Senaryolar Manual Switch'lerle elle seçiliyor, toplu koşu yapılamıyor.
- Yeni model `sim/quad_ftc.slx`, `sim/build_model.m` betiğiyle **kodla üretilir**. Her MATLAB Function bloğunun kaynağı ayrı bir `.m` dosyasında durur ve inceleme kolaylaşır. Konfigürasyon tek bir parametre yapısıyla (`P`) seçilir.
- Eski modeldeki doğrusal olmayan dinamik ve kaskat LQR korunur. Dinamik yeni modele aktuatör (motor) doyumu eklenerek taşınır.

## 1. Ortak altyapı (Furkan: test altyapısı)
| Dosya | İçerik |
|---|---|
| `sim/params_ftc.m` | `P` yapısı: fiziksel parametreler, Ts, LQR ve PID kazançları, sensör gürültüleri, arıza tanımı, FTC ayarları, konfigürasyon seçimi |
| `sim/blocks/plant_dynamics.m` | 6 serbestlik dereceli doğrusal olmayan dinamik (eski kod) |
| `sim/blocks/actuator_mixer.m` | U → motor kuvvetleri → [0, F_max] doyumu → U_uygulanan |
| `sim/blocks/sensors.m` | 12 durum ölçümü (z kanalı = barometre) + yardımcı ölçümler [z_radar; z_gps]; gürültü ve arıza enjeksiyonu (basamak / rampa / kapalı) |
| `sim/blocks/reference_gen.m` | Senaryoya göre referans (hover 5 m; isteğe bağlı manevra) |
| `sim/blocks/controller.m` | `P.ctrl_type` 1 = LQR, 2 = PID; çıkış U (trim dahil) ve dU |
| `sim/blocks/ftc_*.m` | Seçilen FTC yöntemi; çıkışlar y_corr, f_hat, alarm |
| `sim/build_model.m` | Simulink modelini kodla kurar ve kaydeder |
| `sim/run_all.m` | Tüm senaryoları ve konfigürasyonları koşar, sonuçları kaydeder |
| `sim/compute_metrics.m` | Ölçütler |
| `sim/plot_results.m` | Grafikler |

**Ortak arayüz (tüm FTC modülleri):**
```
[y_corr, f_hat, alarm, info] = ftc_xxx(y_main(12), y_aux(2), dU_prev(4), P)
```
- `y_corr`: kontrolcüye giden 12 ölçüm (z düzeltilmiş)
- `f_hat`: barometre bias kestirimi, işaret kuralı **z_meas = z + f**, **z_corr = z_meas − f̂**
- `alarm`: 0 veya 1
- `info`: yönteme özel tanı sinyalleri (artık, seçilen filtre vb.)

**Ortak arayüz (kontrolcüler):**
```
[U, dU] = controller(ref(12), y(12), P)
```

## 2. Kontrolcüler
- **LQR (Levent):** Eski kaskat dlqr korunur. Q_pos = diag(10, 10, 10, 15, 15, 2), R_pos = 0.1·I, Q_att = diag(50, 50, 50, 1, 1, 1), R_att = I.
- **PID (Furkan):** Kaskat yapı.
  - Dış döngü: konum PID, ivme komutu, filtrelenmiş türev, back-calculation anti-windup.
  - İç döngü: açı PID, moment.
  - Kazançlar, adil karşılaştırma için LQR ile **benzer bant genişliğinde** seçilir (kapalı çevrim kutupları raporlanır).
  - Türev ölçüm üzerinden alınır; arıza anında türev darbesini azaltır.

## 3. FTC yöntemleri (barometre bias'ı; yardımcı sensörler radar + GPS)
- **Parite + RLS (Ali Muaz):** İrtifa alt sistemi x = [z, ż], ölçümler [z_b, z_r, z_g, ż], s = 15 pencere, `k_sigma = 7.0` (nominal `P.alt.R` ile; 2× gürültüde yanlış alarm yok).
  - Yapılandırılmış artıklar: r_br (GPS'ten bağımsız), r_bg (radardan bağımsız), r_rg (barometreden bağımsız). W·H_o = 0, W·V_zdot = 0 (dolayısıyla W·H_u = 0; model/kütle hatasından bağımsız 16 örnekli pencere ortalamalı fark artıkları).
  - Tablo ile yalıtım. RLS (λ = 0.90) ile f̂ kestirilir; rampa arızasını da izler.
- **Çoklu EKF (Abdullah Kadir):** 3 filtre, her biri bir irtifa sensörünü dışlar; durum x = [z, ż, 1/m].
  - Süreç modeli z̈ = U₁,app·cosφ_{k−1}·cosθ_{k−1}/m − g (uygulanan itki `U_app` ve önceki adım açılarıyla).
  - Normalize yenilik ölçütü J_j (kayan pencere, `P.ekf.W`), histerezis ve minimum bekleme süresi.
  - Her durumda aktif filtre kestirimi `z_corr = ẑ_{j*}` (sanal irtifa sensörü); alarmda `f̂ = LPF(z_b − ẑ_1)`.
- **SMO (Beyza):** Tan & Edwards. Barometre birinci dereceden filtreyle durum vektörüne eklenir.
  - Gözleyici radar ve ż ile doğrusal düzeltme yapar, filtrelenmiş barometre kanalında ν = ρ·sat(e_f/ε) uygular (`ρ = 3.0`, `ε = 0.05 m`, `nsub = 30`).
  - f̂ = LPF(ν_eq), z_corr = z_b − f̂.

## 4. Senaryolar
| Kod | Durum | Kapsam |
|---|---|---|
| S0 | Arızasız | 2 kontrolcü × {FTC yok + 3 FTC}: nominal performans ve yanlış alarm |
| S1 | 15. saniyede −1 m basamak bias, FTC kapalı | 2 kontrolcü |
| S2 | Aynı arıza, FTC açık | 6 konfigürasyon |
| S3a | Bias genliği −0.3 / −0.5 / −2 m | 6 konfigürasyon |
| S3b | Rampa (drift) 0.1 m/s | 6 konfigürasyon |
| S3c | Gürültü ×2 | 6 konfigürasyon |
| S3d | Kütle +%10 (model uyuşmazlığı) | 6 konfigürasyon |
| S3e | Gürültü tohumu tekrarı (5 seed); ortalama ± std | S2 için |

## 5. Ölçütler (gerçek z üzerinden)
- RMSE_z (tüm koşu ve arıza sonrası), e_max (arıza sonrası)
- Tespit süresi t_d = t_alarm − t_f
- Yanlış alarm (t_f'den önceki alarm sayısı ve süresi)
- Toparlanma süresi (|e_z| < 0.05 m bandına kalıcı dönüş)
- Kestirim hatası |f − f̂| (son 5 s ortalaması)
- Kontrol eforu J_u = Ts·ΣΣ((u_j − u_j0)/u_j,max)²
- Hesaplama yükü (koşu başına süre; FTC'siz koşuya göre oran)

## 6. Çıktılar
- `results/metrics_*.csv`, `results/figures/*.png`
- `report/` altında nihai rapor ve sunum taslağı (Beamer veya Markdown), sonuç tabloları ve grafiklerle

## 7. Uygulama sırası
1. Ortak altyapı ve model kurulumu (ben); S0 ve S1 ile doğrulama
2. PID, Parite+RLS, Çoklu EKF ve SMO modülleri **paralel** geliştirilir (her biri ortak arayüzle, tek başına test edilerek)
3. Entegrasyon; S0'dan eşik ayarı; S2
4. S3 duyarlılık analizi
5. Grafikler, tablolar, rapor ve sunum
