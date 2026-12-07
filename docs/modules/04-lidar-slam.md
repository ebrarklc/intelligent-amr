# Modül 4 — LiDAR ve SLAM ile haritalama

**Durum:** ✅ Tamamlandı (7 Aralık 2026)
**Kod:** [`ros2_ws/src/amr_description`](../../ros2_ws/src/amr_description) (launch, `config/slam.yaml`, URDF) · **Haritalar:** [`maps/`](../../maps)

Robotun üstüne bir **RPLIDAR A3** takıldı. Tarama, robot modeline doğru konum ve yönle bağlandı. **SLAM Toolbox** ile laboratuvarın haritası çıkarıldı. Robot, LiDAR, SLAM ve RViz tek komutla açılıyor. Projenin ay sonu hedefinin ilk yarısı, yani "robot ortamın haritasını çıkarır", çalışıyor.

<p align="center">
  <img src="../images/modul4-lab-v2.png" alt="Laboratuvar haritası lab_v2" width="380">
  <img src="../images/modul4-laboratuvar.jpg" alt="Haritalanan laboratuvar" width="440">
</p>

## Hedefler ve sonuç

| Hedef | Durum |
|---|---|
| LiDAR ROS 2'ye `/scan` olarak bağlı | ✅ 16 kHz, 10 Hz tarama |
| Tarama robot modeline doğru oturuyor (yön, ayna, konum) | ✅ Üç test de geçti |
| SLAM ile ilk harita | ✅ `maps/lab_v1` |
| Döngüsü kapatılmış, temiz lab haritası | ✅ `maps/lab_v2` |
| SLAM ayar dosyası | ✅ `config/slam.yaml` |
| Tek komutla haritalama | ✅ `ros2 launch amr_description mapping.launch.py` |

## LiDAR: Slamtec RPLIDAR A3M1

| Özellik | Değer |
|---|---|
| Firmware / donanım | 1.32 / rev 6 |
| Tarama modu | Sensitivity: 16 000 ölçüm/s, 10 Hz, sürücünün bildirdiği menzil 16 m |
| Bağlantı | USB-seri adaptör, 256 000 baud, `/dev/ttyUSB0` |
| Sürücü | [`sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2) (SDK 2.1.0), `ros2_ws/amr.repos` ile çekiliyor |
| Çerçeve | `lidar_link` |

<p align="center">
  <img src="../images/modul4-lidar-montaj.jpg" alt="LiDAR'ın geçici montajı" width="320"><br>
  <em>Geçici montaj: şeffaf kutunun üstünde. Kalıcı yeri 3 katlı şaside belirlenecek.</em>
</p>

### Montaj ve URDF

| Ölçü | Değer | URDF |
|---|---|---|
| İleri | Arka aksın 17 cm önü | `lidar_x = 0.170` |
| Yana | Ortada | 0 |
| Yükseklik | Dönen kafanın ortası yerden 27 cm | `lidar_z = 0.270` |
| Yön | 180° döndürülmüş | `lidar_yaw = π` |

### Doğrulama testleri

Robotun önünde ~50 cm'de durulup taramadaki iz izlendi:

<p align="center">
  <img src="../images/modul4-yon-once.png" alt="Düzeltmeden önce" width="300">
  <img src="../images/modul4-yon-sonra.png" alt="Düzeltmeden sonra" width="300"><br>
  <em>Solda: robot sağa bakıyor (oklar), insan bacakları ise arkasında görünüyor. Sağda: <code>lidar_yaw = π</code> sonrası bacaklar robotun önünde.</em>
</p>

| Test | Yöntem | Sonuç |
|---|---|---|
| Yön | Robotun önünde dur | Önce arkada göründü → `lidar_yaw = π` → önde ✅ |
| Ayna | Robotun soluna geç | Ekranda robotun sol tarafında ✅ |
| Konum | Cetvelle ölçüm | Geçici değerler (13,4 / 30 cm) → 17 / 27 cm |

RPLIDAR'ın kendi 0° yönü kablo ve motor tarafına göre tanımlı. Montaja göre robotun arkasına bakabiliyor. Sürücüye dokunmadan URDF'de düzeltmek, montaj değiştiğinde de tek bir sayıyı değiştirmek demek.

**Konum neden önemli?** Robot yerinde dönerken LiDAR URDF'de yanlış yerdeyse SLAM, taramanın dönmesini kayma olarak yorumlar ve harita bulanıklaşır.

## SLAM Toolbox

Çevrimiçi, asenkron mod (`online_async`). TF zinciri:

```
map ─(slam_toolbox)─► odom ─(amr_bridge)─► base_footprint ─► base_link ─► lidar_link
```

SLAM, `map → odom` dönüşümünü yayınlayarak odometrinin birikmiş hatasını sürekli düzeltiyor. RViz'deki odometri okları ile haritadaki konum arasındaki fark bu düzeltmeyi gösteriyor.

### `config/slam.yaml`

SLAM Toolbox'ın Humble varsayılanlarından üç değişiklik (dosyada `# AMR:` ile işaretli):

| Parametre | Varsayılan | AMR | Neden |
|---|---|---|---|
| `max_laser_range` | 20 m | **12 m** | Laboratuvar ~10 m; uzak noktalar gürültülü |
| `minimum_travel_distance` / `_heading` | 0,5 m / 0,5 rad | **0,2 m / 0,2 rad** | Robot yerinde hızlı dönüyor (1,95 rad/s); daha sık tarama |
| `map_update_interval` | 5 s | **2 s** | Harita RViz'de daha akıcı güncelleniyor |

## Haritalar

| Harita | Boyut | Not |
|---|---|---|
| [`lab_v1`](../../maps/lab_v1.yaml) | 319 × 180 px (16 × 9 m) | İlk deneme. Oda net; bir kapıdan dışarısı yarım görülmüş. |
| [`lab_v2`](../../maps/lab_v2.yaml) | 169 × 230 px (8,5 × 11,5 m) | Oda çevresinde tur, başlangıçta bitirildi (döngü kapatma). Duvarlar kapalı ve tek çizgi. |

<p align="center">
  <img src="../images/modul4-lab-v1.png" alt="lab_v1" width="420"><br>
  <em>lab_v1: harita robotun başlangıç yönüne göre çizildiği için eğik.</em>
</p>

Çözünürlük 5 cm/piksel. `.pgm` dosyası haritanın resmi, `.yaml` dosyası çözünürlük ve başlangıç noktası. Nav2 (Modül 6) bu dosyaları kullanacak.

## Kullanım

**Kurulum (bir kez):**
```bash
sudo apt install -y python3-vcstool ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup
cd ~/intelligent-amr/ros2_ws
vcs import src < amr.repos           # sllidar_ros2
colcon build --symlink-install
```

**Haritalama** (LiPo takılı, robotun CN5 USB'si ve LiDAR laptopta):
```bash
source install/setup.bash
ros2 launch amr_description mapping.launch.py
# ikinci terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # x ×3, e ×7
# bitince, üçüncü terminal:
ros2 run nav2_map_server map_saver_cli -f ~/intelligent-amr/maps/<isim>
```

**Sadece robot ve LiDAR** (SLAM'siz, RViz `odom` çerçevesinde):
```bash
ros2 launch amr_description bringup.launch.py               # lidar:=false ile LiDAR'sız
```

| Launch argümanı | Varsayılan |
|---|---|
| `port` | `/dev/ttyACM0` (STM32) |
| `lidar_port` | `/dev/ttyUSB0` |
| `lidar` / `rviz` | `true` / `true` |
| `slam_params_file` (mapping) | `config/slam.yaml` |

### İyi harita için
- Yavaş sür; dönüşlerde `j`/`l`'ye kısa kısa dokun ve her dönüşten sonra 1–2 sn bekle.
- Turu **başladığın yerde bitir.** SLAM aynı yeri tekrar görünce birikmiş hatayı düzeltir.
- Robotun önünde değil, arkasında yürü; sen de LiDAR'a engel olarak görünürsün.

## Hata ayıklama geçmişi

| Belirti | Sebep | Çözüm |
|---|---|---|
| İnsan robotun önündeyken taramada arkada görünüyor | RPLIDAR'ın 0° yönü montajda robotun arkasına bakıyor | URDF'de `lidar_yaw = π` |
| RViz'de LiDAR yanlış yerde | URDF'de geçici konum | Cetvelle ölçüp `lidar_x`, `lidar_z` |
| Sadece bringup açıkken RViz "frame [map] does not exist" | SLAM yokken `map` çerçevesi yok | İki RViz ayarı: `robot.rviz` (odom), `amr.rviz` (map) |
| Dört ayrı terminal | LiDAR, robot ve SLAM ayrı başlatılıyordu | `bringup` LiDAR'ı içeriyor, `mapping` SLAM'i ekliyor |
| Haritalama sırasında laptop ve kablolar zorluyor | ROS 2 laptopta, robot USB ile bağlı | Geçici: laptop tekerlekli sandalyede. Kalıcı: Jetson (Modül 5) |

## Bilinen sınırlamalar

- **LiDAR tek bir yatay düzlemi görüyor (yerden 27 cm).** Masa ve sandalye **ayakları** haritada, masa **tablaları** yok. LiDAR'ın üstünde kalan çıkıntılar (masa tablası, rafların kenarı) Nav2 için görünmez. Çözüm: D435i derinlik kamerası engel haritasına eklenecek (Modül 6).
- **LiDAR montajı geçici.** 3 katlı şasiyle kalıcı yeri belirlenecek ve URDF güncellenecek.
- **Robot kabloyla laptopa bağlı.** Daha büyük alanları haritalamak Jetson montajından sonra.
- **Hareket eden insanlar** haritaya iz bırakabiliyor. Haritalama sırasında robotun etrafı boş tutulmalı.

## Sonraki modül

**Modül 5 — Jetson Orin Nano:** ROS 2 tarafı robotun üstündeki Jetson'a taşınacak. USB cihazlarına sabit isimler verilecek (`/dev/amr_stm32`, `/dev/rplidar`). RViz ve teleop laptopta, robot Wi-Fi üzerinden kablosuz çalışacak. Paralelde 3 katlı şasi, E-stop, ana şalter ve sigorta montajı yapılacak.
