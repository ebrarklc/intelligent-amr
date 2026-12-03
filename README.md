# Intelligent AMR — Yapay Zekâ Destekli Otonom Mobil Robot

> **EN:** A differential-drive autonomous mobile robot built step by step, from STM32 motor control to ROS 2 navigation, LiDAR SLAM, stereo vision and LLM-based voice commands, running on an NVIDIA Jetson Orin Nano.

<p align="center">
  <img src="docs/images/robot-modul1.jpg" alt="Modül 1 sonunda robot" width="360">
</p>

Bu proje, ortamın haritasını çıkarabilen, engellerden kaçınabilen ve ileride sesli komutlarla görev alabilen bir otonom mobil robotu (AMR) **modül modül** geliştirir. Her modül kendi başına çalışan, test edilmiş ve belgelenmiş bir adımdır. Bir modülün geçiş testi başarılı olmadan bir sonrakine geçilmez.

## Modüller

| # | Modül | Durum | Doküman |
|---|---|---|---|
| 1 | Telefon kontrollü sürüş (STM32 + BTS7960 + Bluetooth) | ✅ Tamamlandı | [docs/modules/01-telefon-kontrollu-surus.md](docs/modules/01-telefon-kontrollu-surus.md) |
| 2 | Encoder okuma + PI hız kontrolü | ✅ Tamamlandı | [docs/modules/02-encoder-pid.md](docs/modules/02-encoder-pid.md) |
| 3 | STM32 ↔ ROS 2 köprüsü, odometri | ⏳ Sırada | — |
| 4 | URDF ve Gazebo dijital ikizi | — | — |
| 5 | IMU + EKF sensör füzyonu | — | — |
| 6 | LiDAR + SLAM Toolbox ile haritalama | — | — |
| 7 | Nav2 ile otonom navigasyon ve engelden kaçınma | — | — |
| 8 | Frontier tabanlı otonom keşif | — | — |
| 9 | Stereo kamera + YOLO ile nesne algılama | — | — |
| 10 | Anlamsal haritalama | — | — |
| 11 | LLM destekli sesli komut sistemi | — | — |

## Donanım

| Bileşen | Model |
|---|---|
| Ana bilgisayar | NVIDIA Jetson Orin Nano |
| Motor kontrolcü | STM32F407G-DISC1 |
| Motorlar | 2× JGB37-520, 12 V, 1590 RPM, encoder'lı |
| Motor sürücüler | 2× BTS7960 (HW-039) |
| Pil | 4S LiPo, 14,8 V, 6200 mAh |
| Güç dönüştürücüler | XL4016 (12 V, motorlar), LM2596 (5 V, lojik) |
| Kablosuz kontrol | HC-06 Bluetooth |
| Şasi | Diferansiyel sürüş, 125 mm tekerlek, 26 cm aks mesafesi, önde sarhoş teker |
| Planlanan sensörler | 2D LiDAR, IMU, stereo derinlik kamerası |

## Sistem mimarisi

Robot beş katman üzerine kuruluyor. Her katman kendinden önceki katmana dayanıyor; ilk dört katman LLM olmadan da çalışabiliyor.

```mermaid
flowchart TB
    L5["5 · Yapay zekâ ve görev yönetimi<br/>LLM · sesli komut · anlamsal harita"]
    L4["4 · Otonom navigasyon<br/>Nav2 · A* · DWB · Behavior Tree"]
    L3["3 · Algılama ve konumlandırma<br/>LiDAR · stereo kamera · SLAM · EKF · YOLO"]
    L2["2 · ROS 2 haberleşme<br/>node · topic · TF2 · URDF"]
    L1["1 · Gömülü kontrol<br/>STM32 · PWM · encoder · PID · BTS7960"]
    L5 --> L4 --> L3 --> L2 --> L1
```

Motor kontrolü ve çarpışma önleme hiçbir zaman LLM'e bağlı değildir. LLM yalnızca izin verilen üst düzey fonksiyonları çağırabilir.

## Klasör yapısı

```
intelligent-amr/
├── README.md
├── LICENSE
├── docs/
│   ├── modules/        # her modülün dokümanı
│   └── images/         # fotoğraflar ve şemalar
├── firmware/
│   └── amr_motor_bt/   # STM32CubeIDE projesi (Modül 1–2)
├── ros2_ws/
│   └── src/            # ROS 2 paketleri (Modül 3+)
└── hardware/           # CAD, bağlantı şemaları
```

## Hızlı başlangıç

1. `firmware/amr_motor_bt` klasörünü STM32CubeIDE'de **File → Import → Existing Projects into Workspace** ile aç.
2. **Pil takılı değilken** kartı USB ile bağla ve **Run** ile yükle.
3. USB'yi çıkar, pili tak, telefonda HC-06 ile eşleş ve "Arduino Bluetooth RC Car" uygulamasından bağlan.
4. Robot varsayılan olarak **PID modunda** (kontrollü, m/s cinsinden hız). Uygulamadaki ekstra düğme (`X`) **hızlı moda**, (`x`) tekrar PID moduna geçirir.

Ayrıntılar: [Modül 1](docs/modules/01-telefon-kontrollu-surus.md) · [Modül 2](docs/modules/02-encoder-pid.md)

## Güvenlik

- USB ve pil aynı anda takılmaz.
- İlk her testte tekerlekler havada olur.
- Firmware, 1 saniye komut gelmezse motorları durdurur.
- LiPo pil hücre başına 3,5 V'un altına düşürülmez ve şarjı balanslı şarj cihazıyla yapılır.

## Lisans

[MIT](LICENSE)

## Geliştirici

**Ebrar Kılıç** · [LinkedIn](https://www.linkedin.com/in/ebrar-k%C4%B1l%C4%B1%C3%A75/) · [GitHub](https://github.com/ebrarklc)
