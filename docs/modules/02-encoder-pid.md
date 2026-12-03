# Modül 2 — Encoder ve PI hız kontrolü

**Durum:** ✅ Tamamlandı (3 Aralık 2026)
**Kod:** [`firmware/amr_motor_bt`](../../firmware/amr_motor_bt)

Robot artık tekerleklerinin gerçek hızını encoder ile ölçüyor ve her tekerleği PI + feedforward kontrolcüsüyle hedef hızda tutuyor. Telefondan gelen komut "%60 PWM" değil, **"0,5 m/s git"** anlamına geliyor. Modül 1'deki doğrudan PWM sürüşü de "hızlı mod" olarak korunuyor.

## Hedefler ve sonuç

| Hedef | Durum |
|---|---|
| İki encoder doğru yönde ve tutarlı sayıyor | ✅ 274,8 / 275,9 sayım/tur |
| Hız m/s cinsinden ölçülüyor | ✅ 50 ms pencere, 100 Hz |
| Komutlar hedef hız (m/s) olarak veriliyor | ✅ 0,30–1,20 m/s |
| Havada hedef hızı tutma | ✅ 0,05 m/s'de bile kontrollü |
| Yerde kesintisiz, kontrollü sürüş | ✅ 0,3 m/s ve üstü |
| Yerde 20–60 RPM'de (0,13–0,4 m/s) hata ≤ %5 | ⚠️ Kısmen: motor torku sınırda, bkz. Bilinen sınırlamalar |
| PID ve hızlı mod arasında geçiş | ✅ `X` / `x` |

## Encoder bağlantısı

Her motorun encoder soketinden yalnızca 4 ince kablo kullanılıyor. Encoder'lar 3,3 V ile besleniyor, böylece çıkış sinyalleri STM32 pinleri için güvenli.

| Encoder kablosu | Sol motor → STM32 | Sağ motor → STM32 |
|---|---|---|
| Mavi (VCC) | 3V | 3V |
| Siyah (GND) | GND | GND |
| Sarı (A) | PA15 (TIM2_CH1) | PB4 (TIM3_CH1) |
| Yeşil (B) | PB3 (TIM2_CH2) | PB5 (TIM3_CH2) |
| İnce kırmızı, ince beyaz | **Bağlanmaz** (motor uçlarına paralel) | **Bağlanmaz** |

> ⚠️ Jumper kablolar titreşimde gevşeyebiliyor. Bu modülde sol encoder kablosunun çıkması "kod doğru ama hız 0" belirtisi verdi. Kalıcı montajda kilitli konnektör kullanılmalı.

## CubeMX ek ayarları

| Bölüm | Ayar |
|---|---|
| TIM2 (sol) | Encoder Mode TI1 and TI2 (×4), Counter Period 4294967295, Input Filter 8 |
| TIM3 (sağ) | Encoder Mode TI1 and TI2 (×4), Counter Period 65535, Input Filter 8 |
| GPIO | PA15, PB3, PB4, PB5 → Pull-up |
| TIM6 | Prescaler 8399, Counter Period 99 → **100 Hz**, global interrupt açık |
| SYS | Debug: Serial Wire (PB3 boş kalsın diye Trace kapalı) |

## Ölçümler

| Ölçüm | Değer |
|---|---|
| Tekerlek turu başına sayım (sol / sağ) | 274,8 / 275,9 → **275,3** |
| Motor dişli oranı (11 darbe × 4 kenar) | ≈ **1:6,3** |
| Mesafe çözünürlüğü | π × 125 mm / 275,3 = **1,43 mm/sayım** |
| Hız çözünürlüğü (50 ms pencere) | 1 sayım = **28,5 mm/s** |
| Havada, %60 PWM (sol / sağ) | 5,65 / 5,90 m/s → aynı PWM'de **%4 fark** |
| Havada 0,6 m/s için gereken PWM | ~%6–9 |
| Yerde 0,3 m/s için gereken PWM | ~%50–55 |
| Yerde kalkış (durgun sürtünme) | ~%60–70 |
| Yerde yerinde dönüş | Sol teker %81 PWM'de kilitli kaldı |

## Yön düzeltmeleri

"Ön" = sarhoş tekerin olduğu taraf. Ölçümle belirlenen işaretler:

| Sabit | Değer | Anlamı |
|---|---|---|
| `MOTOR_L_SIGN`, `MOTOR_R_SIGN` | −1, −1 | İki motor da kablolamaya göre ters dönüyordu |
| `LEFT_SIGN` | +1 | Sol encoder ileri giderken artı sayıyor |
| `RIGHT_SIGN` | −1 | Sağ encoder ters sayıyor |

Bu düzeltmelerle F komutunda robot öne gidiyor ve iki tekerleğin hızı artı ölçülüyor. PI kontrolcünün çalışması için bu şart: işareti ters bir encoder, kontrolcünün motoru sonuna kadar açmasına yol açar.

## Kontrol mimarisi

```mermaid
flowchart LR
    CMD["Telefon harfi<br/>F / B / L / R"] --> TGT["Hedef hız<br/>m/s"]
    TGT --> RAMP["Rampa<br/>1,5 m/s²"]
    RAMP --> PI["PI + feedforward<br/>100 Hz"]
    PI --> PWM["PWM<br/>TIM1 20 kHz"]
    PWM --> MOT["BTS7960 → motor"]
    MOT --> ENC["Encoder<br/>TIM2 / TIM3"]
    ENC --> VEL["Hız<br/>50 ms pencere"]
    VEL --> PI
```

Kontrol döngüsü TIM6 kesmesinde çalışıyor. Bluetooth telemetrisi ana döngüde ne kadar sürerse sürsün motor kontrolü aksamıyor.

Her tekerlek için:

```
e   = hedef − ölçülen
u0  = U0_STATIC → U0_KIN   (hız 0 → V_STATIC arasında kademeli)
ff  = işaret(hedef) · u0 + KFF · hedef
I  += KI · e · dt           (sadece |hız| ≥ V_STATIC iken, ±I_LIMIT ile sınırlı)
PWM = ff + KP · e + I
```

- **Feedforward:** "Bu hız için yaklaşık şu PWM lazım" tahmini. Taban değeri dururken yüksek (kalkış), dönerken düşük.
- **İntegral dondurma:** Tekerlek dururken integral birikmiyor. Böylece kalkışta hedefin iki katına fırlama (integral şişmesi) oluşmuyor.
- **Hedef 0 ise çıkış 0:** Robot durduğunda kontrolcü onu yerinde tutmaya çalışmıyor.
- **D terimi yok:** Düşük hızda ölçüm gürültülü, D bunu büyütürdü.

## Parametreler

| Sabit | Değer | Anlamı |
|---|---|---|
| `CPR` | 275,3 | Tekerlek turu başına sayım |
| `WHEEL_D`, `TRACK` | 0,125 m, 0,26 m | Tekerlek çapı, aks mesafesi |
| `VEL_N` | 5 | Hız penceresi: 5 × 10 ms |
| `ACC_MAX` | 1,5 m/s² | Hedef hızın ivme sınırı |
| `KFF` | 0,103 | PWM / (m/s), havada ölçüldü |
| `U0_STATIC` / `U0_KIN` | 0,70 / 0,30 | Kalkış / hareket halinde taban PWM (yerde) |
| `V_STATIC` | 0,05 m/s | Kalkış bölgesi |
| `KP` / `KI` | 0,80 / 5,00 | PI kazançları |
| `I_LIMIT` | 0,40 | İntegral sınırı |
| `DUTY_LIMIT` | 1,00 | PWM üst sınırı (12 V buck ile motor nominalinde) |
| `CMD_TIMEOUT_MS` | 1000 | Bu sürede komut gelmezse dur |

## Komutlar ve modlar

| Harf | İşlev |
|---|---|
| F / B / L / R | İleri / geri / yerinde sol / yerinde sağ |
| G / I / H / J | İleri-sol / ileri-sağ / geri-sol / geri-sağ (iç teker %40) |
| S | Dur |
| 0–9 | Hız: 0,30 + 0,08 × kademe m/s (0,30–1,02) |
| q | 1,20 m/s |
| **X** | **Hızlı mod:** doğrudan PWM (0,5–1,0), Modül 1 davranışı |
| **x** | **PID modu** (varsayılan) |

Telemetri (5 Hz, HC-06 üzerinden): `TL VL UL | TR VR UR` = hedef (mm/s), ölçülen hız (mm/s), PWM (binde). Açılışta bir kez `BOOT` yazılır; tekrar görünmesi STM32'nin resetlendiğini gösterir.

## Hata ayıklama geçmişi

| Belirti | Sebep | Çözüm |
|---|---|---|
| Bluetooth'tan hiç veri gelmiyor | Telemetri kodu `while(1)` döngüsünün dışında kalmıştı | Kodu döngünün içine taşımak |
| Sol tekerin hızı sürüşte hep 0 | Sol encoder'ın jumper kablosu çıkmış | Kabloyu yeniden takmak |
| "İleri" tuşunda robot geri gidiyor | İki motor kablolamaya göre ters dönüyor | `MOTOR_x_SIGN = −1` |
| Encoder ileri giderken eksi sayıyor | Ayna simetrik montaj | `LEFT_SIGN`, `RIGHT_SIGN` |
| Hız yanlış hesaplanıyor | `encoder_update()` kesmede iki kez çağrılmıştı | Tek çağrı |
| Yerde dur-kalk | Hareket halindeki taban PWM havadaki ölçümden alınmıştı (%6) | Yere göre %25–30 ve kademeli geçiş |
| Her komut bir tur sürüp bitiyor | RC uygulaması komutu 0,5 sn'den seyrek gönderiyor | Zaman aşımı 1 sn |
| Kalkışta 1 sn bekleyip hedefin 2 katına fırlama | Kalkış gücü düşük, integral şişmesi | Kalkış gücü %60–70, dururken integrali dondurmak |
| Durduktan sonra iterken direnç / kendiliğinden hareket | Hedef 0'da kontrolcü robotu yerinde tutmaya çalışıyordu | Hedef 0 → çıkış 0 |
| Bazı komutlar kayboluyor | Telemetri bekleyerek gönderiliyordu | Kesmeyle gönderim + alımı her döngüde yeniden başlatma |

## Bilinen sınırlamalar

- **Motor torku düşük.** 1590 RPM'lik motorlar (1:6,3) ve 125 mm tekerleklerle yerde 0,3 m/s için ~%50, kalkış için ~%65 PWM gerekiyor. Hızlanma sırasında PWM %90–100'e çıkıyor; kontrolcünün yedek gücü yok.
- **0,3 m/s altında sürünme** ve **yerinde dönüş** sınırda kalıyor. Tırtıklı geniş lastikler yerinde dönüşte zemine çok sürtünüyor.
- **Hız ölçümü kaba.** 50 ms'de 1 sayım = 28,5 mm/s. Hız bu adımlarla ölçülüyor.
- **Açık çevrimde iki motor %4 farklı.** Hızlı modda robot tam düz gitmeyebilir; PID modunda bu fark kapanıyor.

## Önerilen donanım iyileştirmeleri

| Çözüm | Beklenen etki |
|---|---|
| Daha küçük tekerlek (65–85 mm) | Tekerlekteki tork 1,5–2 kat artar |
| Daha düz ve dar lastik | Yerinde dönüşteki sürtünme azalır |
| JGB37-520'nin daha yüksek redüksiyonlu (~1:30, ~330 RPM) versiyonu | Tork ~5 kat artar; gövde aynı olduğu için montaj büyük ihtimalle uyar |

## Sonraki modül

**Modül 3 — STM32 ↔ ROS 2 köprüsü ve odometri:** encoder sayımlarından robotun konumu (x, y, θ) hesaplanacak. STM32 ile Jetson arasında paket tabanlı bir UART protokolü kurulacak ve ROS 2'de `/cmd_vel` → tekerlek hızları, encoder → `/odom` ve TF yayınlanacak.
