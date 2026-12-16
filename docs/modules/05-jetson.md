# Modül 5 — Jetson: robotun üstündeki bilgisayar

**Durum:** ✅ Tamamlandı (16 Aralık 2026). Robot, Jetson'la birlikte pilden çalışarak laboratuvarı kablosuz haritaladı.
**Kod:** [`scripts/`](../../scripts) · [`ros2_ws/src/amr_description/launch`](../../ros2_ws/src/amr_description/launch)

Modül 4'te robot, iki USB kablosuyla laptopa bağlıydı; haritalama sırasında laptopu robotun peşinden taşımak gerekiyordu. Bu modülde ROS 2 tarafı robotun üstüne konacak bir **NVIDIA Jetson**'a taşınıyor. Laptop yalnızca **izleme ve kumanda** ekranı olarak kalıyor ve Wi-Fi üzerinden bağlanıyor.

<p align="center">
  <img src="../images/modul5-robot-3kat.jpg" alt="Üç katlı robot: altta güç ve motor sürücüler, ortada Jetson, üstte LiDAR" width="360">
  <img src="../images/modul5-lab-v3.png" alt="Kablosuz çıkarılan laboratuvar haritası" width="420"><br>
  <em>Solda: modülün sonunda robot. Alt katta güç, motor sürücüler ve E-stop, orta katta Jetson, üst katta LiDAR. Sağda: robotun hiçbir kablo olmadan çıkardığı ilk harita (<code>maps/lab_v3</code>).</em>
</p>

## Neden Jetson?

| | Laptop | Jetson (robotun üstünde) |
|---|---|---|
| Robot kablolu mu? | Evet, laptopa | Hayır; Wi-Fi yalnızca izleme için |
| Wi-Fi koparsa | Robot ve harita durur | Robot ve SLAM çalışmaya devam eder, sadece görüntü kesilir |
| Sonraki modüller (YOLO, LLM) | GPU yok | 1024 çekirdekli Ampere GPU |

Kural: **robotun çalışması için gereken her şey robotun üstünde çalışır.** Wi-Fi üzerinden yalnızca insanın görmesi ve kumanda etmesi gereken şeyler gider.

```mermaid
flowchart LR
    subgraph ROBOT["Robotun üstü"]
        STM["STM32<br/>motor + odometri"] <-->|"USB<br/>/dev/amr_stm32"| J
        LID["RPLIDAR A3"] -->|"USB<br/>/dev/rplidar"| J
        J["Jetson Orin NX<br/>amr_bridge · robot_state_publisher<br/>sllidar · SLAM Toolbox"]
    end
    subgraph LAP["Laptop"]
        RV["RViz"]
        TEL["teleop"]
    end
    J -- "Wi-Fi · ROS 2 (domain 42)<br/>/map · /scan · /tf · /odom" --> RV
    TEL -- "/cmd_vel" --> J
```

## Donanım

| Özellik | Değer |
|---|---|
| Kart | NVIDIA Jetson **Orin NX 16 GB** (Orin Nano geliştirme kiti taşıyıcı kartı üzerinde) |
| İşlemci / RAM | 8 çekirdek / 16 GB |
| Depolama | 456 GB NVMe SSD |
| Yazılım | JetPack 6.2.1 (L4T R36.4), Ubuntu 22.04, **ROS 2 Humble** (laptopla aynı) |
| Adaptör | 19 V, 2,37 A (45 W) |

Kart başka projelerde de kullanılabileceği için kurulum **izole** tutuldu: her şey `~/intelligent-amr` altında, sistem ayarlarından yalnızca bizim USB cihazlarımızı etkileyen udev kuralı eklendi.

## Adımlar: ne, neden, nasıl

### 1. Repoyu kurmak

**Ne:** Repo Jetson'a klonlandı, LiDAR sürücüsü `vcs` ile çekildi, üç paket derlendi.

**Neden `vcs import`?** LiDAR sürücüsü (`sllidar_ros2`) bizim kodumuz değil, Slamtec'in. Kopyasını repoya koymak yerine `ros2_ws/amr.repos` dosyasında "şu adresten, şu sürümü çek" diye yazıyoruz. Yeni bir bilgisayarda tek komutla aynı kurulum çıkıyor.

```bash
git clone https://github.com/ebrarklc/intelligent-amr.git
cd intelligent-amr/ros2_ws
vcs import src < amr.repos
colcon build --symlink-install
```

`sllidar_ros2` derlenirken çıkan çok sayıda `warning` Slamtec'in kendi kodundan geliyor; zararsız.

### 2. Sabit cihaz isimleri (udev)

**Sorun:** Linux, USB seri cihazlara takılma sırasına göre isim veriyor (`ttyACM0`, `ttyUSB0`, `ttyUSB1`…). Bir gün LiDAR önce takılırsa ya da başka bir USB cihazı eklenirse isimler kayar ve köprü yanlış cihaza bağlanır.

**Çözüm:** Her cihazın kimliğine göre kalıcı bir takma ad veren bir udev kuralı ([`scripts/udev/99-intelligent-amr.rules`](../../scripts/udev/99-intelligent-amr.rules)).

| Takma ad | Cihaz | Üretici:Ürün |
|---|---|---|
| `/dev/amr_stm32` | STM32 sanal seri port | `0483:5740` (STMicroelectronics) |
| `/dev/rplidar` | LiDAR'ın USB adaptörü | `10c4:ea60` (Silicon Labs CP2102) |

Kural **seri numarasını** da kontrol ediyor. Aynı Jetson'a başka bir projenin STM32'si ya da CP2102'li bir cihazı takılsa bile bizim isimlerimizi almıyor. Launch dosyalarının varsayılan portları artık bu isimler.

```bash
sudo cp scripts/udev/99-intelligent-amr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/amr_stm32 /dev/rplidar
```

Aynı kural laptopa da kuruldu; robot hangi bilgisayara takılırsa takılsın isimler aynı.

### 3. Ortam betiği ve domain numarası

**ROS_DOMAIN_ID nedir?** Aynı ağdaki ROS 2 sistemlerini birbirinden ayıran bir kanal numarası. Farklı numaradaki makineler birbirini hiç duymaz. Laboratuvarda başka robotlar varken komutların karışmaması için önemli.

**Durum:** Jetson'da başka biri `60`, laptopta `42` ayarlamıştı. İlk testte laptop Jetson'ı bu yüzden duymadı. Jetson'ın ayarına dokunmamak için projenin kanalını **42** seçtik ve bunu sistem yerine bir betiğe yazdık.

[`scripts/amr_env.sh`](../../scripts/amr_env.sh) tek satırla terminali hazırlıyor:

```bash
source ~/intelligent-amr/scripts/amr_env.sh
# → ROS_DOMAIN_ID=42, Fast DDS ayarı, ROS 2 ve bizim çalışma alanımız
```

**Kural:** projeyle ilgili her yeni terminalde, laptopta da Jetson'da da önce bu satır çalıştırılır.

### 4. Docker IP çakışması (en uzun süren sorun)

<p align="center">
  <img src="../images/modul5-tf-hatasi.png" alt="RViz: Frame odom does not exist" width="520"><br>
  <em>Konular laptopta listeleniyor, LiDAR verisi geliyor; ama odometri ve TF hiç gelmiyor.</em>
</p>

**Belirti:** `ros2 topic list` laptopta bütün konuları gösteriyordu. Ama verilere bakınca:

| Konu | Laptopa geldi mi? |
|---|---|
| `/scan` | ✅ |
| `/odom`, `/joint_states`, `/tf_static` | ❌ |

Kodda bir değişiklik yoktu; aynı launch laptopta sorunsuz çalışıyordu.

**Teşhis:** İki makinenin IP listesinde ortak bir adres vardı:

```
Laptop:  192.168.68.101  172.17.0.1
Jetson:  192.168.68.104  172.17.0.1   ← aynı!
```

`172.17.0.1`, iki makinede de kurulu olan **Docker'ın sanal ağ kartı** (`docker0`); Docker her makinede varsayılan olarak bu adresi kullanıyor. ROS 2'nin ağ katmanı (Fast DDS), karşı tarafa ulaşılabilecek **bütün** adreslerini bildiriyor. Jetson bazı konuların verisini laptopun "172.17.0.1" adresine göndermeye çalışınca paket aslında **Jetson'ın kendi Docker kartına** gidiyor ve makineden hiç çıkmıyordu. Hangi konunun hangi adresi seçtiğine göre bazıları geliyor, bazıları gelmiyordu.

**Çözüm:** ROS 2'ye yalnızca Wi-Fi ve loopback adreslerini kullanmasını söyleyen bir ayar dosyası ([`scripts/fastdds_amr.xml`](../../scripts/fastdds_amr.xml)). Docker'a ve sistem ayarlarına dokunulmadı; dosyayı yalnızca `amr_env.sh` çalıştırılan terminaller kullanıyor.

```xml
<interfaceWhiteList>
  <address>127.0.0.1</address>
  <address>192.168.68.100</address>   <!-- laptop (16 Aralık'tan beri) -->
  <address>192.168.68.101</address>   <!-- laptop (eski adres) -->
  <address>192.168.68.104</address>   <!-- Jetson -->
</interfaceWhiteList>
```

> ⚠️ Modem bir gün laptopa ya da Jetson'a farklı bir IP verirse bağlantı yine kopar. Bu, 16 Aralık'ta gerçekten yaşandı: laptop `.101` yerine `.100` aldı. `/scan` ve `/tf` laptopa geliyordu ama `tf2_echo` ve RViz "frame odom does not exist" diyordu. `hostname -I` ile yeni adrese bakıp listeye eklemek sorunu çözdü. Kalıcı çözüm: modemde iki cihaza sabit IP (DHCP rezervasyonu).

### 5. Saat kontrolü

ROS 2 mesajları zaman damgasıyla gidiyor. İki makinenin saati farklıysa RViz mesajları "çok eski" ya da "gelecekten" diye reddeder. Jetson'ın saat dilimi New York (EST), laptopunki İstanbul. Ama ikisi de NTP ile senkron ve ROS zamanları saat diliminden bağımsız (UTC tabanlı); yani sorun yok. Ortak kullanımdaki Jetson'ın saat dilimine dokunulmadı.

### 6. SLAM'i Jetson'a taşımak

`mapping.launch.py`'ye `rviz` argümanı eklendi. Jetson'da ekran olmadığı için RViz kapalı başlatılıyor, laptopta ayrıca açılıyor.

<p align="center">
  <img src="../images/modul5-rviz-wifi.png" alt="Wi-Fi üzerinden robot ve LiDAR" width="380">
  <img src="../images/modul5-slam-jetson.png" alt="Jetson'da SLAM, laptopta RViz" width="380"><br>
  <em>Solda: robot ve LiDAR Wi-Fi üzerinden laptopta. Sağda: SLAM Jetson'da çalışıyor, laptop yalnızca izliyor.</em>
</p>

**Neden SLAM Jetson'da, laptopta değil?** SLAM'in taramaları gecikmesiz alması gerekiyor. Wi-Fi bir anlığına takılırsa laptoptaki SLAM taramaları kaçırır ve harita bozulur. Jetson'da çalışırsa Wi-Fi yalnızca görüntüyü taşır; bağlantı kopsa bile harita çıkmaya devam eder.

### 7. Jetson'ı robotun pilinden beslemek

**Ne:** Jetson, kendi adaptörü yerine robotun 4S LiPo'sundan besleniyor. Arada voltaj dönüştürücü **yok**; yalnızca sigorta ve anahtar var.

**Neden dönüştürücüsüz?** Taşıyıcı kartın DC girişi **9–20 V** kabul ediyor. 4S LiPo'nun voltajı ise **13,2 V (boş) ile 16,8 V (tam dolu)** arasında, yani hiçbir zaman bu aralığın dışına çıkmıyor. 19 V adaptörün değeri bir "gereklilik" değil, aralığın içinde bir değer. Ucuz bir yükseltici modül de denendi (13,2–16,8 V girişte 18,9 V sabit çıkış verdi), ama araya fazladan bir arıza noktası koymak yerine doğrudan besleme seçildi.

```mermaid
flowchart LR
    BAT["4S LiPo<br/>13,2–16,8 V"] --> T["T-konnektör<br/>(şimdilik ana şalter)"]
    T --> F20["20 A sigorta"]
    F20 --> WA["Wago PİL+"]
    WA --> XL["XL4016 → 12 V<br/>motor sürücüler, LM2596 → STM32"]
    WA --> F5["5 A sigorta"]
    F5 --> KCD["KCD1 anahtar<br/>(yalnızca Jetson)"]
    KCD --> DC["DC fiş<br/>iç +, dış −"]
    DC --> J["Jetson"]
    ES["E-stop"] -. "BTS7960 EN hattını keser<br/>(motor gücünü değil)" .-> XL
```

| Parça | Görevi |
|---|---|
| 20 A sigorta (sarı) | Bütün sistemin ana koruması |
| 5 A sigorta (kahverengi) | Yalnızca Jetson hattı. Jetson en fazla ~3 A çeker; kablo kısa devre olursa bu sigorta atar, motor tarafı etkilenmez. |
| KCD1 anahtar | Jetson'ı motorlardan bağımsız açıp kapatmak için. AC etiketli olduğu için ana şalter olarak **kullanılmadı**; 3 A'lik Jetson hattında rahat çalışıyor. |
| E-stop | Motor sürücülerin EN hattını keser. Jetson'ın beslemesi E-stop'tan **önce** alınır: acil stopta motorlar durur, Jetson kapanmaz. |

**Jetson'ı takmadan önce yapılan testler** (fiş Jetson'a takılı değilken):

| # | Test | Sonuç |
|---|---|---|
| 1–3 | Süreklilik, artı–eksi arasında kısa devre yok, hatlar çapraz değil | ✅ |
| 4 | Fişte voltaj, KCD1 açık / kapalı | +15,34 V / 0 V ✅ |
| 5 | Kutup: fişin **içi +, dışı −** | ✅ |
| 6–7 | Kabloları oynatırken voltaj sabit | ✅ |
| 8 | Motorlar çalışırken ve ani başlat-durdur sırasında fişteki en düşük voltaj | 15,33 V (sınır 13 V) ✅ |
| 9 | 2 dakika sürüşten sonra sigorta, anahtar ve lehimlerde ısınma | Yok ✅ |

Testler sırasında kutusundan **yanık** çıkan bir 5 A sigorta yakalandı (süreklilik vermiyordu) ve değiştirildi.

**Açma sırası:** Jetson'ın kendi adaptörü çıkarılmış → KCD1 = O → pil takılır (STM32 açılır, Jetson kapalı) → KCD1 = I → yaklaşık 1 dakika sonra `ssh`.
**Kapatma sırası:** `sudo shutdown now` → fan durana kadar 15–20 sn → KCD1 = O → pil çıkarılır. Önce yazılım kapanır, sonra elektrik kesilir; aksi halde Jetson'ın diski bozulabilir.

> ⚠️ Jetson'ın kendi adaptörü ile pil hattı **asla aynı anda** takılmaz.

### 8. Üç katlı gövde ve yeni LiDAR konumu

Alüminyum profillerle üç kat kuruldu (katlar arası 10,5 cm ve 10 cm). Alt katta güç, motor sürücüler ve E-stop; orta katta Jetson, plastik kutusunda ve distanslarla; üst katta LiDAR. LiDAR'ın tarama düzlemi artık E-stop'un, kabloların ve Jetson'ın üstünde.

| URDF değeri | Eski (geçici montaj) | Yeni (üst kat) |
|---|---|---|
| `lidar_x` (arka aksın önü) | 0,170 m | **0,105 m** |
| `lidar_z` (zeminden) | 0,270 m | **0,400 m** |
| `lidar_yaw` | π | π (kablo çıkışı robotun arkasına bakıyor) |

Yön testi: robotun önünde durunca RViz'de kırmızı okun ucunda görünmek. Yerde denge testinde (ileri-geri ani duruş, E-stop) devrilme ya da kalkma olmadı. Olduğu yerde dönüşte sarhoş teker biraz zorlanıyor; Nav2'de dönüş hızı ve ivmesi bununla birlikte ayarlanacak.

## Kullanım

**Jetson** (laptoptan `ssh ika@192.168.68.104`):
```bash
source ~/intelligent-amr/scripts/amr_env.sh
ros2 launch amr_description bringup.launch.py rviz:=false     # robot + LiDAR
ros2 launch amr_description mapping.launch.py rviz:=false     # + SLAM
```

**Laptop:**
```bash
source ~/intelligent-amr/scripts/amr_env.sh
rviz2 -d ~/intelligent-amr/ros2_ws/src/amr_description/rviz/robot.rviz   # bringup için (odom)
rviz2 -d ~/intelligent-amr/ros2_ws/src/amr_description/rviz/amr.rviz     # mapping için (map)
ros2 run teleop_twist_keyboard teleop_twist_keyboard                      # ayrı terminalde
```

**Haritayı kaydetmek** (SLAM açıkken, laptopta; `/map` Wi-Fi üzerinden geliyor, böylece harita doğrudan git'e eklenebiliyor):
```bash
cd ~/intelligent-amr && source scripts/amr_env.sh
ros2 run nav2_map_server map_saver_cli -f maps/<isim>
```

**Saat kontrolü** (iki makine arasındaki fark 1 sn'den az olmalı):
```bash
ssh ika@192.168.68.104 'date -u +%T.%N'; date -u +%T.%N
```

## Sorun giderme

| Belirti | Kontrol | Çözüm |
|---|---|---|
| Laptop hiçbir konuyu görmüyor | İki tarafta `echo $ROS_DOMAIN_ID` | İki terminalde de `amr_env.sh` |
| Konular görünüyor ama veri yok | `ros2 topic echo /odom --once` | IP'ler değişmiş olabilir: `hostname -I`, `fastdds_amr.xml` |
| `ros2 topic list` eski konuları gösteriyor | — | `ros2 daemon stop` |
| Köprü "Port acilamadi" | `ls -l /dev/amr_stm32` | Robotun LiPo'su takılı mı, CN5 bağlı mı; udev kuralı kurulu mu |
| Yeni terminalde "Package not found" | — | `source ~/intelligent-amr/scripts/amr_env.sh` |
| `/tf` geliyor ama "frame odom does not exist" | `hostname -I` | Laptopun IP'si değişmiş, `fastdds_amr.xml`'e ekle |
| Jetson açılmıyor | Fişte voltaj, KCD1, 5 A sigorta | Sigortanın sürekliliğini ölç |

## Sonuç ve sıradaki adım

Robot artık bağımsız: güç pilden, hesaplama Jetson'da; Wi-Fi yalnızca izleme ve kumanda için. Sonraki modül **Nav2**: kaydedilen haritada robota "şuraya git" demek ve engellerden kaçınmak.

Açık kalan işler:
- DC değerli bir ana şalter (≥ 20 A) ya da şalter + otomotiv rölesi. Şimdilik T-konnektör ana şalter.
- Modemde laptop ve Jetson için sabit IP.
- LiDAR montajını kalıcı sabitlemek (kablo çıkışı arkaya bakacak şekilde).

Kaynak: Jetson Orin Nano Developer Kit Carrier Board Specification (DC jak 9–20 V); [NVIDIA geliştirici forumu](https://forums.developer.nvidia.com/t/which-regulator-module-is-recommended-to-supply-to-my-jetson-orin-nano-super-dev-kit-8gb/373986).
