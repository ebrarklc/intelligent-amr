# Modül 3 — STM32 ↔ ROS 2 köprüsü ve odometri

**Durum:** ✅ Tamamlandı (7 Aralık 2026)
**Kod:** [`firmware/amr_motor_bt`](../../firmware/amr_motor_bt) · [`ros2_ws/src/amr_bridge`](../../ros2_ws/src/amr_bridge) · [`ros2_ws/src/amr_description`](../../ros2_ws/src/amr_description)

Robot artık bir **ROS 2 robotu**. STM32 encoder sayımlarından konumunu (x, y, θ) kendisi hesaplıyor ve USB üzerinden bilgisayara gönderiyor. ROS 2 tarafında bir köprü düğümü bunu `/odom` ve TF olarak yayınlıyor, `/cmd_vel` hız komutlarını da robota iletiyor. Gerçek ölçülerle bir robot modeli (URDF) var; köprü, model ve RViz tek komutla açılıyor. SLAM ve Nav2'nin bir robottan beklediği iki şey, `/cmd_vel` girişi ve `/odom` + TF çıkışı, hazır.

<p align="center">
  <img src="../images/modul3-rviz-iz.png" alt="RViz'de odometri izi" width="640">
</p>

## Hedefler ve sonuç

| Hedef | Durum |
|---|---|
| Encoder'dan odometri (x, y, θ) | ✅ 100 Hz, orta nokta yöntemi |
| Tekerlek çapı ve etkin aks kalibrasyonu | ✅ 127,6 mm / 0,325 m |
| Bilgisayarla güvenilir haberleşme | ✅ USB CDC, sağlama toplamlı satır protokolü |
| Bozuk komutun robotu hareket ettirmemesi | ✅ Sağlama toplamı tutmayan satır reddediliyor |
| `/cmd_vel` → robot | ✅ 20 Hz, teleop ile sürüldü |
| Robot → `/odom` + TF `odom → base_footprint` | ✅ 50,0 Hz, 40 sn'de 0 bozuk satır |
| Robot modeli (URDF) ve tek komutla başlatma | ✅ `ros2 launch amr_description bringup.launch.py` |
| Zeminde 1 m düz: odometri hatası | ✅ **%0,1** |
| Zeminde tam tur: açı hatası | ✅ **~%3** |
| Telefon kumandası çalışmaya devam ediyor | ✅ USB susunca Bluetooth devreye giriyor |

## Sistem mimarisi

```mermaid
flowchart LR
    subgraph PC["Laptop / Jetson · ROS 2 Humble"]
        TEL["teleop / Nav2"] -->|/cmd_vel| BR["amr_bridge<br/>serial_bridge"]
        BR -->|/odom| RV["RViz · SLAM · Nav2"]
        BR -->|TF odom→base_footprint| RV
        BR -->|/joint_states| RSP["robot_state_publisher<br/>(URDF)"]
        RSP -->|TF base_link→teker, LiDAR| RV
    end
    subgraph STM["STM32F407 · 100 Hz"]
        USB["USB CDC<br/>CN5"] --> CTRL["PI + senkron<br/>hız kontrolü"]
        ENC["Encoder"] --> ODO["Odometri<br/>x, y, θ"]
        ODO --> USB
        CTRL --> MOT["BTS7960 → motorlar"]
        MOT --> ENC
        BT["HC-06<br/>telefon"] --> CTRL
    end
    BR <-->|"$V … / $O …<br/>/dev/ttyACM0"| USB
```

## Odometri

Her 10 ms'de (TIM6 kesmesi) iki tekerin aldığı yol hesaplanıyor ve konum **orta nokta yöntemiyle** güncelleniyor:

```
ds_l, ds_r = sayım × (π · WHEEL_D / CPR)
ds  = (ds_r + ds_l) / 2
dθ  = (ds_r − ds_l) / TRACK
x  += ds · cos(θ + dθ/2)
y  += ds · sin(θ + dθ/2)
θ  += dθ              (−π … +π aralığında tutulur)
```

Aynı `TRACK`, ters yönde de kullanılıyor: ROS 2'den gelen (v, ω) komutu tekerlek hızlarına `v_l = v − ω·TRACK/2`, `v_r = v + ω·TRACK/2` ile çevriliyor.

### Kalibrasyon

| Sabit | İlk değer | Test | Sonuç |
|---|---|---|---|
| `WHEEL_D` | 125 mm (etiket) | Robot elle 1 m itildi, odometri 990 / 970 mm dedi | **127,6 mm** |
| `TRACK` | 0,26 m | Robot elle 180° çevrildi, odometri ~225° dedi | **0,325 m** (etkin) |

**Fiziksel ve etkin aks farkı:** Tekerlek merkezleri arası fiziksel olarak **30,5 cm** (dış genişlik 36,5 cm − lastik 6 cm). Odometride kullanılan **etkin** değer 32,5 cm. Geniş ve tırtıklı lastikler dönerken zemine tek bir noktadan değil geniş bir yüzeyden basıyor ve biraz kayıyor; etkin aralık bu yüzden fiziksel aralıktan büyük çıkıyor. Modelde (URDF) fiziksel ölçü, odometride etkin ölçü kullanılıyor.

## USB protokolü

STM32'nin **CN5 (USB OTG FS)** portu sanal seri port (CDC) olarak çalışıyor. Windows'ta `COMx`, Linux'ta `/dev/ttyACM0` olarak görünüyor; sürücü gerekmiyor. Baud hızı önemsiz.

Her mesaj tek bir ASCII satırı, NMEA tarzı:

```
$<gövde>*<CS>\r\n        CS = '$' ile '*' arasındaki tüm karakterlerin XOR'u (2 hane hex)
```

| Yön | Mesaj | Anlamı | Sıklık |
|---|---|---|---|
| PC → robot | `$V,<v>,<w>*CS` | v: mm/s, w: mrad/s | 20 Hz (köprü) |
| PC → robot | `$Z*5A` | Odometriyi sıfırla | Açılışta |
| Robot → PC | `$O,<ms>,<x>,<y>,<θ>,<vl>,<vr>*CS` | ms: robot zamanı, x/y: mm, θ: mrad, vl/vr: mm/s | 50 Hz |

Örnekler: `$V,200,0*54` (0,2 m/s ileri), `$V,0,1000*67` (1 rad/s sola dön), `$V,0,0*56` (dur).

**Neden sağlama toplamı?** Modül 2'de Bluetooth üzerinden gelen bir `F` (0x46) tek bit bozulup `B`'ye (0x42) döndü ve robot ileri yerine geri gitti. USB'de bunun olmaması için her satır doğrulanıyor; tutmayan satır atılıyor ve `U` sayacı artıyor. Testte `$V,200,0*55` gönderildi: tekerlekler hiç dönmedi, `U` arttı.

### Komut önceliği ve zaman aşımı

```
USB'den son 500 ms içinde $V geldi mi?   → evet: ROS 2 komutu (her zaman PID modu)
Bluetooth'tan son 1 sn içinde harf geldi mi? → evet: telefon komutu
hiçbiri                                     → dur
```

Köprü `/cmd_vel` gelirken komutu saniyede 20 kez tekrarlıyor, böylece robotun 500 ms'lik süresi hiç dolmuyor. `/cmd_vel` 1 saniye kesilirse köprü **bir kez** `$V,0,0` gönderip susuyor. Robot yarım saniye sonra telefon kumandasına geri dönüyor. Laptop kilitlenir ya da kablo çıkarsa robot en geç 0,5 sn'de duruyor.

## ROS 2 paketleri

### `amr_bridge` — seri köprü (Python)

| Arayüz | Tür | Açıklama |
|---|---|---|
| `/cmd_vel` | abone, `geometry_msgs/Twist` | `linear.x` ve `angular.z` kullanılıyor, `max_v` / `max_w` ile sınırlı |
| `/odom` | yayın, `nav_msgs/Odometry` | konum, yönelim, hız ve kovaryans; 50 Hz |
| TF `odom → base_footprint` | yayın | `publish_tf:=false` ile kapatılabilir (ileride EKF yayınlayacak) |
| `/joint_states` | yayın | tekerlek açıları, hızlardan integral alınarak (RViz'de tekerlekler dönsün diye) |

| Parametre | Varsayılan | |
|---|---|---|
| `port` | `/dev/ttyACM0` | |
| `odom_frame` / `base_frame` | `odom` / `base_footprint` | |
| `track` / `wheel_radius` | 0,325 / 0,0638 m | `/odom` hız hesabı ve `/joint_states` için |
| `cmd_rate` / `cmd_timeout` | 20 Hz / 1,0 s | |
| `max_v` / `max_w` | 0,8 m/s / 3,0 rad/s | |
| `reset_on_start` | `true` | açılışta `$Z` gönderir |

Kablo çıkarsa düğüm çökmüyor; port geri gelene kadar yeniden bağlanmayı deniyor. 5 saniyede bir `odom satiri (~50 Hz), N bozuk satir` raporu yazıyor.

### `amr_description` — robot modeli ve bringup

<p align="center">
  <img src="../images/modul3-rviz-model.png" alt="RViz'de robot modeli" width="560">
</p>

TF ağacı (REP-105):

```
odom ─(amr_bridge)─► base_footprint ─► base_link ─┬─► chassis_link
                                     (aks ortası)  ├─► left_wheel_link   (continuous)
                                                   ├─► right_wheel_link  (continuous)
                                                   ├─► caster_link
                                                   └─► lidar_link        (geçici konum)
```

Ölçüler `urdf/amr.urdf.xacro` dosyasının başında `xacro:property` olarak duruyor:

| Ölçü | Değer |
|---|---|
| Şasi plakası | 29,8 × 24,5 cm, alt yüzü yerden 11 cm |
| Tahrik aksı | plakanın arka kenarından 1,5 cm içeride |
| Teker çapı / genişliği | 127,6 mm / 6 cm |
| Teker merkezleri arası | 30,5 cm (dış genişlik 36,5 cm) |
| Sarhoş teker | plakanın ön kenarından 5 cm içeride |
| LiDAR | **geçici:** plaka ortası, yerden 30 cm |

## Kullanım

**Tek seferlik kurulum (Ubuntu 22.04 + ROS 2 Humble):**
```bash
sudo usermod -aG dialout $USER        # seri port izni (sonra oturumu kapat-aç)
sudo apt install -y python3-serial ros-humble-teleop-twist-keyboard
cd ~/intelligent-amr/ros2_ws
colcon build --symlink-install
```

**Çalıştırma:** LiPo takılı ve CN5 laptopa bağlı olmalı.
```bash
cd ~/intelligent-amr/ros2_ws && source install/setup.bash
ros2 launch amr_description bringup.launch.py            # köprü + model + RViz
ros2 launch amr_description bringup.launch.py rviz:=false port:=/dev/ttyACM1
```

**Klavyeyle sürme** (ikinci terminal):
```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Zeminde `x` tuşuna 3 kez (0,36 m/s) ve `e` tuşuna 7 kez (1,95 rad/s) basılıyor. Daha düşük dönüş hızında yerinde dönüş takılıyor (bkz. Bilinen sınırlamalar).

## Test sonuçları

### Haberleşme
| Test | Sonuç |
|---|---|
| `/odom` yayın sıklığı | **49,99 Hz**, sapma 0,6 ms |
| 40 sn boyunca bozuk satır | **0** |
| Doğru komut `$V,200,0*54` | Tekerlekler ~0,5 sn döndü, durdu |
| Bozuk komut `$V,200,0*55` | Hiç hareket yok, `U` sayacı arttı |
| Teleop `i` / `,` / `j` / `l` | 4 yön doğru |

### Zemin testleri

<p align="center">
  <img src="../images/modul3-zemin-1m.png" alt="1 m düz gidiş" width="420">
  <img src="../images/modul3-tam-tur.png" alt="Yerinde tam tur" width="420">
</p>

| Test | Odometri | Gerçek | Hata |
|---|---|---|---|
| Düz ileri (0,36 m/s) | x = 118,4 cm | ~118,5 cm (metre) | **%0,1** |
| Yana kayma, aynı test | y = 7,5 cm sola | gözle "hafif sola" | Odometri kaymayı görüyor |
| Yerinde sola tam tur (1,95 rad/s) | 385° | ~375° (fayans derzine göre) | **~%3** |

<p align="center">
  <img src="../images/modul3-tam-tur-zemin.jpg" alt="Tam turdan sonra robot, fayans derzine göre ~15° fazla dönmüş" width="300"><br>
  <em>Tam turdan sonra: aks fayans derzine göre ~15° fazla dönmüş, odometri 25° fazla diyor.</em>
</p>

Açı hatası, durdurma anındaki el hatasıyla aynı mertebede olduğu için `TRACK` değiştirilmedi. Bu seviyedeki açı kayması Modül 6'da LiDAR tarama eşleştirmesiyle düzeltilecek.

## CubeMX ek ayarları

| Bölüm | Ayar |
|---|---|
| USB_OTG_FS | Mode: **Device_Only** (PA11 / PA12) |
| USB_DEVICE | Class: **Communication Device Class (Virtual Port Com)** |
| Clock | PLL /Q = **7** → USB için 48 MHz (HSE 8 MHz, /M 4, ×N 168, /P 2) |
| TIM6 | Counter Period **99** (100 değil) → tam 100 Hz |

`usbd_cdc_if.c` içinde iki satır eklendi: `extern void amr_usb_rx(uint8_t *buf, uint32_t len);` ve `CDC_Receive_FS` başında `amr_usb_rx(Buf, *Len);`. Gelen baytlar kesmede yalnızca satıra toplanıyor; ayrıştırma ana döngüde yapılıyor.

## Modül 2'ye göre değişen parametreler

| Sabit | Modül 2 | Modül 3 | Neden |
|---|---|---|---|
| `WHEEL_D` | 0,125 m | **0,1276 m** | 1 m itme testi |
| `TRACK` | 0,26 m | **0,325 m** | 180° dönüş testi (etkin aks) |
| `KP` / `KI` / `I_LIMIT` | 0,80 / 5,00 / 0,40 | **1,00 / 3,00 / 0,20** | Zemin testlerinde yeniden ayarlandı |
| `ACC_MAX` | 1,5 m/s² | **1,0 m/s²** | Zemin testlerinde yeniden ayarlandı |
| `KSYNC` | — | **0,50** | Yeni: iki tekerin hedeften sapmasını eşitleyen senkron terimi |
| `USB_TIMEOUT_MS` | — | **500** | Yeni |
| `ODOM_PERIOD_MS` | — | **20** | Yeni: 50 Hz odometri |

Bluetooth telemetrisi de değişti: `X=<mm> Y=<mm> A=<derece> | VL=<mm/s> VR=<mm/s> | U=<bozuk USB satırı>`. Telefondan `Z` gönderilince odometri sıfırlanıyor.

## Hata ayıklama geçmişi

| Belirti | Sebep | Çözüm |
|---|---|---|
| Kontrol döngüsü 100 değil 99 Hz | TIM6 Counter Period 100 girilmişti | 99 (sayaç 0'dan başlıyor) |
| `X` (hızlı mod) gönderince odometri sıfırlanıyor | `Z` dalı `X` dalının içine yapıştırılmıştı | Ayrı `else if` |
| Bluetooth'ta "ileri" komutu robotu geri götürdü | Tek bitlik telsiz hatası: `F` → `B` | USB'de sağlama toplamı |
| İlk zemin turunda sol motor baskın | İki motor aynı PWM'de %4 farklı | `KSYNC` senkron terimi |
| RViz: "No tf data, frame [odom] does not exist" | Köprü kapanmıştı / robotun gücü yoktu | Köprüyü ve robotu açmak; launch tüm düğümleri birlikte açıyor |
| RViz'de dev sarı disk | Odometri kovaryansında z/roll/pitch = 10⁶ ("ölçülmüyor") | Odometry görüntüsünde Covariance kapalı |
| Yeni terminalde "Package not found" | `~/.bashrc` başka bir çalışma alanını yüklüyor | `source install/setup.bash` |
| `git push` şifreyi kabul etmiyor | GitHub terminalde hesap şifresi kabul etmiyor | Personal access token (`repo` yetkisi) |

## Bilinen sınırlamalar

- **Kablo bağlantısı.** Robot şimdilik USB kablosuyla laptopa bağlı. Jetson robotun üstüne takılınca kablo robotun içinde kalacak.
- **Motor torku düşük** (Modül 2'den devam). Yerinde dönüş ancak ~1,9 rad/s ve üstünde (teker başına ~0,3 m/s) güvenilir.
- **Açı hatası ~%3.** Tırtıklı lastikler dönüşte kayıyor; kayma miktarı zemine göre değişir. IMU (Modül 5) ve LiDAR (Modül 6) bunu düzeltecek.
- **Zaman damgası** robotun değil bilgisayarın saatinden; USB gecikmesi (~1 ms) ihmal edildi.
- **LiDAR konumu geçici.** Sensör takılınca `lidar_x`, `lidar_z` ölçülüp güncellenecek.

## Sonraki modül

**Modül 4 — URDF ve Gazebo dijital ikizi:** URDF bu modülde hazırlandı. Modül 4'te aynı model Gazebo'ya taşınacak ve simülasyondaki robot gerçek robotla aynı arayüzü (`/cmd_vel`, `/odom`, TF) kullanacak. Böylece SLAM ve Nav2 ayarları önce simülasyonda denenebilecek. Paralelde ROS 2 tarafı Jetson Orin Nano'ya kurulacak ve robot kablodan kurtulacak.
