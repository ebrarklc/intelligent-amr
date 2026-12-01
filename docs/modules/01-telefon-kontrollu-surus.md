# Modül 1 — Telefon kontrollü sürüş

**Durum:** ✅ Tamamlandı (1 Aralık 2026)
**Kod:** [`firmware/amr_motor_bt`](../../firmware/amr_motor_bt)

Robot 4S LiPo pille kendi gücüyle çalışıyor ve Android telefondan Bluetooth üzerinden ileri, geri, sağa ve sola sürülüyor.

```
Telefon → HC-06 → STM32F407 (USART3) → TIM1 PWM → 2× BTS7960 → 2× JGB37-520
```

Motor kontrolü bu modülde **açık çevrim**: PWM değeri doğrudan veriliyor, tekerleğin gerçek hızı ölçülmüyor. Hız ölçümü ve PID Modül 2'de eklenecek.

<p align="center">
  <img src="../images/guc-karti.jpg" alt="Güç ve sürücü katı" width="320">
</p>

## Hedefler ve sonuç

| Hedef | Durum |
|---|---|
| Robot kendi pilinden çalışıyor | ✅ |
| STM32 laptop olmadan çalışıyor | ✅ |
| Telefondan ileri / geri / sağ / sol | ✅ |
| Komut kesilince 0,5 s içinde otomatik duruş | ✅ |
| Yerde yeterli güç ve hız | ✅ (kalkış takviyesi + 12 V) |
| Encoder ile hız ölçümü | ⏳ Modül 2 |

## Donanım

| Parça | Model / değer | Görevi |
|---|---|---|
| Pil | 4S1P LiPo, 14,8 V, 6200 mAh, 40C | Ana güç |
| Motor buck | XL4016, çıkış 12,0 V | İki BTS7960'ın beslemesi |
| Lojik buck | LM2596, çıkış ~5 V (girişi 12 V hattından) | STM32 5V pini ve HC-06 |
| Motor sürücü | 2× BTS7960 (HW-039), EN pinleri VCC'ye köprülü | Motor başına bir H-köprü |
| Motor | 2× JGB37-520, 12 V, 1590 RPM | Tahrik |
| Mikrodenetleyici | STM32F407G-DISC1 (MB997E) | PWM üretimi, komut çözme, güvenlik |
| Bluetooth | HC-06, 9600 baud (HC-05 ile de çalışır) | Telefondan komut |

## Bağlantı şeması

```mermaid
flowchart LR
    BAT["4S LiPo<br/>14,8 V"] --> XL["XL4016<br/>12 V"]
    XL --> BTSL["Sol BTS7960"]
    XL --> BTSR["Sağ BTS7960"]
    XL --> LM["LM2596<br/>~5 V"]
    LM --> MCU["STM32F407<br/>DISC1"]
    LM --> BT["HC-06"]
    PHONE(["Telefon"]) -.Bluetooth.-> BT
    BT -- "UART 9600" --> MCU
    MCU -- "PWM PE9 / PE11" --> BTSL
    MCU -- "PWM PE13 / PE14" --> BTSR
    BTSL --> ML["Sol motor"]
    BTSR --> MR["Sağ motor"]
```

Bütün toprak (GND) hatları ortaktır. Sol ve sağ, robotun arkasından öne (sarhoş teker tarafına) bakarken belirlenir.

### Sürücüler → STM32

| Sürücü pini | Sol BTS | Sağ BTS |
|---|---|---|
| RPWM (ileri) | PE9 (TIM1_CH1) | PE13 (TIM1_CH3) |
| LPWM (geri) | PE11 (TIM1_CH2) | PE14 (TIM1_CH4) |
| VCC (EN'lerle köprülü) | 3V | 3V |
| GND | GND | GND |
| R_IS, L_IS | Boş | Boş |
| M+ / M− | Sol motor kalın kırmızı / siyah | Sağ motor kalın kırmızı / siyah |

### HC-06 → STM32

| HC-06 | STM32 |
|---|---|
| VCC | 5V |
| GND | GND |
| TXD | PD9 (USART3_RX) |
| RXD | PD8 (USART3_TX) |

USART2 (PA2/PA3) bilerek kullanılmadı: DISC1 kartında ST-LINK'in sanal seri portu bu pinlerle çakışabilir.

### Motor kabloları (multimetreyle doğrulandı)

| Kablo | Görevi | Bağlantı |
|---|---|---|
| Kalın kırmızı / siyah | Motor gücü | BTS M+ / M− |
| İnce kırmızı, ince beyaz | Encoder kartı üzerinden motor uçlarına paralel | **Bağlanmaz**, yalıtılır |
| İnce siyah | Encoder GND | Modül 2 → STM32 GND |
| İnce mavi | Encoder VCC | Modül 2 → STM32 3V |
| İnce sarı | Encoder A | Modül 2 → sol PA15, sağ PB4 |
| İnce yeşil | Encoder B | Modül 2 → sol PB3, sağ PB5 |

> ⚠️ İnce kırmızı ve beyaz kablolar motor uçlarına doğrudan bağlıdır. STM32'ye bağlanırsa pine motor gerilimi gelir.

Sol motorda kalın kablolar encoder kartındaki M1/M2'ye çapraz lehimlenmiştir. Kalın kırmızıya + verildiğinde iki motor da robotu ileri iter.

## Ölçümler

| Ölçüm | Sağ motor | Sol motor |
|---|---|---|
| Bobin direnci | 7,5–11,3 Ω | 7,9–13,4 Ω |
| Havada kalkış gerilimi / akımı | 2,0 V / 0,11 A | 2,0 V / 0,14 A |
| Encoder hatları ↔ motor ucu | Açık devre | Açık devre |

| Gerilim | Değer |
|---|---|
| 4S pil | 15,8 V (hücre başı ~3,95 V) |
| XL4016 çıkışı | 12,0 V |
| LM2596 çıkışı | 4,82 V |

4S pil sınırları: tam dolu 16,8 V · kullanımı bırak 14,0 V · asla altına inme 13,2 V.

## CubeMX yapılandırması

Proje `STM32F407VGTx` için **MCU Selector** ile oluşturuldu (Board Selector, kartın ses ve ivmeölçer pinlerini açtığı için kullanılmadı).

| Bölüm | Ayar |
|---|---|
| SYS | Debug: Serial Wire |
| RCC | HSE: Crystal/Ceramic Resonator |
| Saat | 8 MHz → /M 4 → ×N 168 → /P 2 = **168 MHz** |
| Bus | APB1 42 MHz (timer 84 MHz), APB2 84 MHz (timer 168 MHz) |
| TIM1 | CH1–CH4 PWM Generation → PE9, PE11, PE13, PE14 |
| TIM1 parametreleri | Prescaler 0, Counter Period 8399 → **20 kHz**, auto-reload preload Enable |
| USART3 | Asynchronous, PD8/PD9, 9600 baud, 8N1 |
| NVIC | USART3 global interrupt açık |

## Firmware

Kod `Core/Src/main.c` içinde, yalnızca `USER CODE` bloklarında.

**Çalışma mantığı**

1. Telefondan gelen her harf USART3 kesmesinde okunur.
2. Harf, iki tekerleğin hedef PWM değerini belirler.
3. Ana döngü her 10 ms'de çıkışı hedefe rampayla yaklaştırır.
4. Robot dururken hareket komutu gelirse 150 ms boyunca %80 PWM ile kalkış takviyesi verilir.
5. 0,5 s komut gelmezse hedef sıfırlanır ve robot durur.

**Komutlar** — Android: "Arduino Bluetooth RC Car" (Andi.Co)

| Harf | Hareket | Sol teker | Sağ teker |
|---|---|---|---|
| F | İleri | + | + |
| B | Geri | − | − |
| L | Yerinde sola | − | + |
| R | Yerinde sağa | + | − |
| G / I | İleri-sol / ileri-sağ | iç teker %40 | |
| H / J | Geri-sol / geri-sağ | iç teker %40 | |
| S | Dur | 0 | 0 |
| 0–9 | Hız kademesi | 0,40 + 0,06 × kademe | |
| q | En yüksek hız | 1,00 | |

**Parametreler**

| Sabit | Değer | Anlamı |
|---|---|---|
| `DUTY_LIMIT` | 1,00 | PWM üst sınırı (12 V buck ile motor nominalinde) |
| `CMD_TIMEOUT_MS` | 500 | Bu sürede komut gelmezse dur |
| `RAMP_STEP` | 0,02 | 10 ms'deki en büyük değişim |
| `DEADZONE` | 0,30 | Sıfır olmayan komutun en düşük PWM'i |
| `KICK_DUTY` / `KICK_MS` | 0,80 / 150 ms | Duruştan kalkış takviyesi |

## Çalıştırma

**Kod yükleme**

1. Pili çıkar.
2. Mini-USB'yi CN1'e (ST-LINK) tak.
3. **Run** ile yükle (Debug ile değil: debugger duraklatınca PWM çalışmaya devam eder).
4. `Download verified successfully` yazısını gör, USB'yi çıkar.

**Sürüş**

1. İlk denemede tekerlekler havada olsun.
2. Pili tak; HC-06 LED'i hızlı yanıp söner.
3. Telefonda HC-06'yı Bluetooth menüsünden **yalnızca eşleştir** (şifre 1234 veya 0000).
4. Uygulamada dişli → *Connect to car* → HC-06. LED sabit yanar.
5. Kapatırken önce pili çıkar.

## Test geçmişi

| Deneme | Sonuç | Değişiklik |
|---|---|---|
| PWM 0,25, sınır %60 | Havada yavaş, yerde hareket yok | Ölü bölge atlama + kalkış takviyesi |
| Ölü bölge 0,30, takviye %70 | Yerde hareket ediyor, yavaş | PWM sınırı %100, takviye %80 |
| PWM sınırı %100 | İyi | Buck 11 V → 12 V |
| Buck 12 V | Çok iyi | Son durum |

## Bilinen sınırlamalar

- Açık çevrim: aynı PWM, pilin doluluğuna ve zemine göre farklı hız verir; robot tam düz gitmeyebilir.
- Motorların redüksiyonu düşük (1590 RPM), düşük hızda tork sınırlı.
- Pil hattında henüz sigorta ve ana şalter yok.

## Sonraki modül

**Modül 2 — Encoder + PID:** encoder'lar TIM2 (PA15/PB3) ve TIM3'e (PB4/PB5) bağlanacak, 100 Hz kontrol döngüsünde her tekerleğin hızı PID ile tutulacak. Geçiş kriteri: yerde 20–60 RPM aralığında hedef hızın %5'i içinde kalmak.
