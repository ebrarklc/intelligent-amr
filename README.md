# Intelligent AMR — Yapay Zekâ Destekli Otonom Mobil Robot

> **EN:** A differential-drive autonomous mobile robot built step by step, from STM32 motor control to ROS 2 navigation, LiDAR SLAM, stereo vision and LLM-based voice commands, running on an NVIDIA Jetson Orin Nano.

<p align="center">
  <img src="docs/images/robot-modul3-ust.jpg" alt="Robot, Modül 3 sonunda" width="360">
  <img src="docs/images/modul3-rviz-iz.png" alt="RViz'de robot modeli ve odometri izi" width="430">
</p>

Bu proje, ortamın haritasını çıkarabilen, engellerden kaçınabilen ve ileride sesli komutlarla görev alabilen bir otonom mobil robotu (AMR) **modül modül** geliştirir. Her modül kendi başına çalışan, test edilmiş ve belgelenmiş bir adımdır. Bir modülün geçiş testi başarılı olmadan bir sonrakine geçilmez.

## Modüller

| # | Modül | Durum | Doküman |
|---|---|---|---|
| 1 | Telefon kontrollü sürüş (STM32 + BTS7960 + Bluetooth) | ✅ Tamamlandı | [docs/modules/01-telefon-kontrollu-surus.md](docs/modules/01-telefon-kontrollu-surus.md) |
| 2 | Encoder okuma + PI hız kontrolü | ✅ Tamamlandı | [docs/modules/02-encoder-pid.md](docs/modules/02-encoder-pid.md) |
| 3 | STM32 ↔ ROS 2 köprüsü, odometri, URDF | ✅ Tamamlandı | [docs/modules/03-ros2-kopru-odometri.md](docs/modules/03-ros2-kopru-odometri.md) |
| 4 | URDF ve Gazebo dijital ikizi | ⏳ Sırada | — |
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
| Bilgisayar bağlantısı | USB CDC (STM32 CN5), sağlama toplamlı satır protokolü |
| Kablosuz kontrol | HC-06 Bluetooth |
| Şasi | Diferansiyel sürüş, 29,8 × 24,5 cm plaka, 127,6 mm tekerlek, 30,5 cm teker aralığı, önde sarhoş teker |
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
│   └── amr_motor_bt/   # STM32CubeIDE projesi: motor, PID, odometri, USB
├── ros2_ws/
│   └── src/
│       ├── amr_bridge/       # STM32 ↔ ROS 2 seri köprüsü (/cmd_vel, /odom, TF)
│       └── amr_description/  # URDF modeli + bringup launch
└── hardware/           # CAD, bağlantı şemaları
```

## Hızlı başlangıç

1. `firmware/amr_motor_bt` klasörünü STM32CubeIDE'de **File → Import → Existing Projects into Workspace** ile aç.
2. **Pil takılı değilken** kartı USB ile bağla ve **Run** ile yükle.
3. USB'yi çıkar, pili tak, telefonda HC-06 ile eşleş ve "Arduino Bluetooth RC Car" uygulamasından bağlan.
4. Robot varsayılan olarak **PID modunda** (kontrollü, m/s cinsinden hız). Uygulamadaki ekstra düğme (`X`) **hızlı moda**, (`x`) tekrar PID moduna geçirir.

### ROS 2 ile sürmek (Ubuntu 22.04 + Humble)

5. Pil takılıyken kartın **alttaki micro-USB'sini (CN5)** bilgisayara bağla; Linux'ta `/dev/ttyACM0` olarak görünür.
6. Derle ve başlat:
   ```bash
   cd ros2_ws
   colcon build --symlink-install && source install/setup.bash
   ros2 launch amr_description bringup.launch.py
   ```
7. İkinci terminalde `ros2 run teleop_twist_keyboard teleop_twist_keyboard` ile sür. USB'den komut gelmediğinde robot telefon kumandasını dinlemeye devam eder.

Ayrıntılar: [Modül 1](docs/modules/01-telefon-kontrollu-surus.md) · [Modül 2](docs/modules/02-encoder-pid.md) · [Modül 3](docs/modules/03-ros2-kopru-odometri.md)

## Güvenlik

- Programlama USB'si (ST-LINK, CN1) ve pil aynı anda takılmaz. Haberleşme USB'si (CN5) karta güç vermez; onu kullanırken pil takılı olur.
- İlk her testte tekerlekler havada olur.
- Firmware, Bluetooth'tan 1 sn, USB'den 0,5 sn komut gelmezse motorları durdurur. Sağlama toplamı tutmayan USB komutları reddedilir.
- LiPo pil hücre başına 3,5 V'un altına düşürülmez ve şarjı balanslı şarj cihazıyla yapılır.

## Lisans

[MIT](LICENSE)

## Geliştirici

**Ebrar Kılıç** · [LinkedIn](https://www.linkedin.com/in/ebrar-k%C4%B1l%C4%B1%C3%A75/) · [GitHub](https://github.com/ebrarklc)
