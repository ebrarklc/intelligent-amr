# Intelligent AMR — Yapay Zekâ Destekli Otonom Mobil Robot

> **EN:** A differential-drive autonomous mobile robot built step by step, from STM32 motor control to ROS 2 navigation, LiDAR SLAM, stereo vision and LLM-based voice commands, running on an NVIDIA Jetson Orin NX.

<p align="center">
  <img src="docs/images/robot-modul3-ust.jpg" alt="Robot, Modül 3 sonunda" width="360">
  <img src="docs/images/modul4-lab-v2.png" alt="Robotun çıkardığı laboratuvar haritası" width="300">
</p>

Bu proje, ortamın haritasını çıkarabilen, engellerden kaçınabilen ve ileride sesli komutlarla görev alabilen bir otonom mobil robotu (AMR) **modül modül** geliştirir. Her modül kendi başına çalışan, test edilmiş ve belgelenmiş bir adımdır. Bir modülün geçiş testi başarılı olmadan bir sonrakine geçilmez.

## Modüller

| # | Modül | Durum | Doküman |
|---|---|---|---|
| 1 | Telefon kontrollü sürüş (STM32 + BTS7960 + Bluetooth) | ✅ Tamamlandı | [01](docs/modules/01-telefon-kontrollu-surus.md) |
| 2 | Encoder okuma + PI hız kontrolü | ✅ Tamamlandı | [02](docs/modules/02-encoder-pid.md) |
| 3 | STM32 ↔ ROS 2 köprüsü, odometri, URDF | ✅ Tamamlandı | [03](docs/modules/03-ros2-kopru-odometri.md) |
| 4 | LiDAR + SLAM Toolbox ile haritalama | ✅ Tamamlandı | [04](docs/modules/04-lidar-slam.md) |
| 5 | Jetson Orin NX: robot üstü bilgisayar, kablosuz çalışma | ✅ Tamamlandı | [05](docs/modules/05-jetson.md) |
| 6 | Nav2 ile otonom navigasyon ve engelden kaçınma | — | — |
| 7 | IMU (D435i) + EKF sensör füzyonu | — | — |
| 8 | Gazebo dijital ikizi | — | — |
| 9 | Frontier tabanlı otonom keşif | — | — |
| 10 | Stereo derinlik kamerası (D435i) + YOLO ile nesne algılama | — | — |
| 11 | Anlamsal haritalama | — | — |
| 12 | LLM destekli sesli komut sistemi | — | — |

Mekanik: 3 katlı şasi, E-stop, sigortalı güç dağıtımı ve Jetson'ın pilden beslenmesi Modül 5'te tamamlandı. DC değerli ana şalter sırada.

## Donanım

| Bileşen | Model |
|---|---|
| Ana bilgisayar | NVIDIA Jetson Orin NX 16 GB (JetPack 6.2.1, ROS 2 Humble) |
| Motor kontrolcü | STM32F407G-DISC1 |
| Motorlar | 2× JGB37-520, 12 V, 1590 RPM, encoder'lı |
| Motor sürücüler | 2× BTS7960 (HW-039) |
| Pil | 4S LiPo, 14,8 V, 6200 mAh |
| Güç dönüştürücüler | XL4016 (12 V, motorlar), LM2596 (5 V, lojik) |
| Bilgisayar bağlantısı | USB CDC (STM32 CN5), sağlama toplamlı satır protokolü |
| Kablosuz kontrol | HC-06 Bluetooth |
| Şasi | Diferansiyel sürüş, 29,8 × 24,5 cm plaka, 127,6 mm tekerlek, 30,5 cm teker aralığı, önde sarhoş teker |
| LiDAR | Slamtec RPLIDAR A3M1 (16 kHz, 10 Hz) |
| Derinlik kamerası (planlı) | Intel RealSense D435i (dahili IMU ile) |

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
├── maps/               # SLAM ile çıkarılan haritalar (.pgm + .yaml)
├── docs/
│   ├── modules/        # her modülün dokümanı
│   └── images/         # fotoğraflar ve şemalar
├── firmware/
│   └── amr_motor_bt/   # STM32CubeIDE projesi: motor, PID, odometri, USB
├── ros2_ws/
│   ├── amr.repos           # dış paketler (sllidar_ros2)
│   └── src/
│       ├── amr_bridge/       # STM32 ↔ ROS 2 seri köprüsü (/cmd_vel, /odom, TF)
│       └── amr_description/  # URDF, bringup ve mapping launch, SLAM ayarları
├── scripts/            # amr_env.sh, udev kuralı, Fast DDS ayarı
└── hardware/           # CAD, bağlantı şemaları
```

## Hızlı başlangıç

1. `firmware/amr_motor_bt` klasörünü STM32CubeIDE'de **File → Import → Existing Projects into Workspace** ile aç.
2. **Pil takılı değilken** kartı USB ile bağla ve **Run** ile yükle.
3. USB'yi çıkar, pili tak, telefonda HC-06 ile eşleş ve "Arduino Bluetooth RC Car" uygulamasından bağlan.
4. Robot varsayılan olarak **PID modunda** (kontrollü, m/s cinsinden hız). Uygulamadaki ekstra düğme (`X`) **hızlı moda**, (`x`) tekrar PID moduna geçirir.

### ROS 2 ile sürmek (Ubuntu 22.04 + Humble)

5. Pil takılıyken kartın **alttaki micro-USB'sini (CN5)** bilgisayara bağla; Linux'ta `/dev/ttyACM0` olarak görünür.
6. Derle ve başlat (LiDAR USB'si de takılı):
   ```bash
   cd ros2_ws
   vcs import src < amr.repos
   colcon build --symlink-install && source install/setup.bash
   ros2 launch amr_description bringup.launch.py     # robot + LiDAR + RViz
   ros2 launch amr_description mapping.launch.py     # + SLAM: harita çıkar
   ```
7. İkinci terminalde `ros2 run teleop_twist_keyboard teleop_twist_keyboard` ile sür. USB'den komut gelmediğinde robot telefon kumandasını dinlemeye devam eder.

Ayrıntılar: [Modül 1](docs/modules/01-telefon-kontrollu-surus.md) · [Modül 2](docs/modules/02-encoder-pid.md) · [Modül 3](docs/modules/03-ros2-kopru-odometri.md) · [Modül 4](docs/modules/04-lidar-slam.md) · [Modül 5](docs/modules/05-jetson.md)

## Güvenlik

- Programlama USB'si (ST-LINK, CN1) ve pil aynı anda takılmaz. Haberleşme USB'si (CN5) karta güç vermez; onu kullanırken pil takılı olur.
- İlk her testte tekerlekler havada olur.
- Firmware, Bluetooth'tan 1 sn, USB'den 0,5 sn komut gelmezse motorları durdurur. Sağlama toplamı tutmayan USB komutları reddedilir.
- LiPo pil hücre başına 3,5 V'un altına düşürülmez ve şarjı balanslı şarj cihazıyla yapılır.

## Lisans

[MIT](LICENSE)

## Geliştirici

**Ebrar Kılıç** · [LinkedIn](https://www.linkedin.com/in/ebrar-k%C4%B1l%C4%B1%C3%A75/) · [GitHub](https://github.com/ebrarklc)
