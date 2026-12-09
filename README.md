# ros2-distributed-guard

**Distributed ROS 2 Robotics with Timing and Fault Resilience**
Robot Tasarımı ve Uygulamaları (2026–2027) · **Konu No: 24** · Alan: Distributed Robotics & Real-Time Systems

**Grup G02:** Fatih Soyer · Batuhan Özdemir · Yusuf Pehlivan · Yasin Can Keleş · Eren Bozacı

> **Durum (2026-11-15):** Kod, simülasyon, birim testleri, deney paketi (106 koşu + QoS kıyaslaması), sonuç tabloları,
> şekiller ve teorik rapor tamamlandı. **Eksikler:** üyelerin CV'leri (`cv/`), Ubuntu üzerinde doğrulama.
> Ayrıntı için [İlerleme Günlüğü](#9-yol-haritası-ve-ilerleme-günlüğü).

| Kontrolcü çöktü — guard **var** | Kontrolcü çöktü — guard **yok** |
|---|---|
| ![guard var](assets/kill_controller_guard.gif) | ![guard yok](assets/kill_controller_noguard.gif) |
| 157 ms'de tespit, 0,43 m'de güvenli duruş, yeniden başlatma sonrası görev sürüyor | Robot son komutla 4,7 m sürüyor, 6 çarpışma |

---

## 1. Amaç, problem tanımı ve kapsam

Bir robotun perception, localization, mapping, planning ve control bileşenleri ayrı düğümlerde çalışır. Bu
proje, tek bilgisayardaki ideal çalışma ile dağıtık bir robot sisteminin karşılaştığı gerçek zamanlı
sorunları **tek bir otonom görev** üzerinde inceler: gecikme, jitter, bant genişliği paylaşımı, dolan
kuyruklar, saat kayması ve bir düğümün çöküp yeniden başlaması robotun hareket güvenliğini nasıl etkiler ve
sistem buna nasıl dayanır?

Görev: 24 × 14 m'lik bir fabrika katında, kat planında olmayan paletler ve hareketli bir yük arabası varken
yol noktalarını sırayla ziyaret eden diferansiyel sürüşlü bir mobil robot.

![Tam görev](assets/demo_distributed.gif)

**İş paketleri**

| İP | İçerik | Durum |
|---|---|---|
| İP1 | Simülasyon: robot, lidar, odometri, dünya | tamam |
| İP2 | Otonomi zinciri: algılama, EKF konum kestirimi, haritalama, A* planlama, yol takibi | tamam |
| İP3 | Güvenlik bekçisi (guard), kademeli bozulma, checkpoint ile toparlanma | tamam |
| İP4 | Dört yerleşim kipi ve ağ bağlantısı emülatörü | tamam |
| İP5 | Hata enjeksiyonu ve deney çalıştırıcısı, izleme/tanılama | tamam |
| İP6 | Deney paketi (E1–E11 + QoS kıyaslama) ve analiz | tamam |
| İP7 | Teorik rapor | tamam |
| İP8 | CV'ler, Ubuntu doğrulaması | **bekliyor** |

**Kapsam dışı:** gerçek donanım, birden çok fiziksel makine, fizik tabanlı simülasyon, sert gerçek zaman güvencesi
(bkz. [rapor §6.5](docs/rapor.md#65-sınırlılıklar)).

## 2. Yöntemler ve algoritmalar

| Bileşen | Yöntem |
|---|---|
| Konum kestirimi | EKF: odometri tahmini + reflektör menzil–kerteriz düzeltmesi, gecikmiş ölçüm desteği |
| Haritalama | Log-odds occupancy grid (kat planı ön bilgi) |
| Planlama | 8-komşuluklu A* + engele yakınlık maliyeti + görüş hattı kısaltma, 1 Hz yeniden planlama |
| Yol takibi | Regulated Pure Pursuit, 20 Hz |
| Güvenlik | Durum makinesi (NOMINAL → DEGRADED → SAFE_STOP) + fren mesafesi hız sınırı |
| Hata tespiti | Varış gözcüsü, veri yaşı denetimi, DDS Deadline/Liveliness olayları, heartbeat |
| Toparlanma | Yeniden başlatma, durum checkpoint'i, TRANSIENT_LOCAL konular |
| Ağ emülasyonu | Bant genişliği kuyruğu (FIFO / öncelikli) + gecikme + jitter + kayıp + kesinti |

## 3. Yöntem seçim gerekçeleri ve alternatifler

Özet (ayrıntı: [`docs/rapor.md` §3.4](docs/rapor.md)):

- **EKF** (alternatif: parçacık filtresi, scan matching): düşük işlem yükü; kovaryansı guard'a "konum ne
  kadar güvenilir" bilgisini verir.
- **A\*** (alternatif: Dijkstra, RRT\*, Hybrid-A\*): ızgarada en kısa yol garantisi, ~5 ms planlama süresi.
- **Pure Pursuit** (alternatif: DWA, MPC, PID): tek parametreli ve kararlı; engel güvenliği guard'dadır.
- **Kural tabanlı guard** (alternatif: öğrenme tabanlı anomali tespiti): deterministik ve test edilebilir.
- **Hafif 2B simülatör** (alternatif: Gazebo): ölçülen büyüklük ROS 2 iletişim/zamanlama davranışıdır; fizik
  motorunun işlemci yükü ve zamanlama gürültüsü ölçümü kirletir. Simülatör standart ROS 2 arayüzlerini
  kullandığı için otonomi düğümleri değiştirilmeden Gazebo'ya taşınabilir.
- **Uygulama katmanı ağ emülatörü** (alternatif: `tc netem`): geliştirme ortamı Windows; her platformda aynı
  çalışır ve deney sırasında anlık ayarlanır.

## 4. Sistem mimarisi ve çalışma akışı

```mermaid
flowchart LR
    SIM[sim] -- /scan --> PER[perception]
    SIM -- /odom --> LOC[localization]
    PER -- /landmarks --> LOC
    PER -- /scan_filtered --> MAP[mapping]
    LOC -- /pose --> MAP & PLN & CTL
    MIS[mission] -- /goal --> PLN[planner]
    MAP -- /map --> PLN
    PLN -- /plan --> CTL[controller]
    CTL -- /cmd_vel_nav --> GRD[guard]
    SIM -. "/scan (bağımsız kanal)" .-> GRD
    GRD == /cmd_vel ==> SIM
```

Her düğüm ayrı bir süreçtir. Her mesajın zaman damgası türediği **ölçüm anını** taşır; böylece zincirin her
noktasında `şimdi − stamp` uçtan uca veri yaşını verir. Guard, kontrolcü ile motor arasındaki son savunma
hattıdır: veri bayatlarsa hızı düşürür, akış kesilirse durdurur.

Yerleşim kipleri: `central` (tek süreç), `distributed` (süreç başına düğüm), `split_edge` (kontrol döngüsü
robotta), `split_cloud` (kontrol döngüsü ağ üstünden). Tam diyagramlar, konu/QoS tablosu ve guard durum
makinesi: [`docs/mimari.md`](docs/mimari.md).

## 5. Geliştirme araçları ve simülasyon ortamı

ROS 2 Jazzy (RoboStack) · Python 3.12 / `rclpy` · Fast DDS ve Cyclone DDS · `pixi` · NumPy, SciPy, pandas,
Matplotlib · RViz2 · pytest. Geliştirme ve ölçüm: Windows 11, 20 mantıksal çekirdek, 16 GB RAM.
Simülasyon: `simulation/r2g_sim` (100 Hz kinematik, 360 ışınlı lidar, kayan odometri, çarpışma tespiti),
dünya tanımı `simulation/r2g_sim/worlds/factory.yaml`.

## 6. Klasör düzeni

| Yol | İçerik |
|---|---|
| `src/r2g_core/` | Otonomi düğümleri ve algoritmalar |
| `src/r2g_chaos/` | Ağ emülatörü, CPU yükü, QoS kıyaslama |
| `src/r2g_bringup/` | Launch dosyası, parametreler, RViz ayarı, yerleşim tabloları |
| `simulation/` | Simülatör düğümü ve dünya dosyası |
| `scripts/` | Deney çalıştırıcı, analiz, GIF üretici, launch sarmalayıcısı |
| `scenarios/` | Deney senaryoları (`suite.yaml`, `demo_distributed.yaml`) |
| `tests/` | Birim testleri (29 test) |
| `docs/` | [Teorik rapor](docs/rapor.md) ve [mimari belgesi](docs/mimari.md) |
| `results/` | `summary.csv`, `tables/`, `figures/`, `qos_bench/`, `runs/` (koşu başına özet ve grafikler) |
| `references/` | Kaynakça |
| `cv/` | Grup üyelerinin CV'leri (**henüz eklenmedi**) |
| `assets/` | Tanıtım GIF'leri |
| `pixi.toml`, `requirements.txt` | Bağımlılıklar |

## 7. Kurulum ve çalıştırma

Tek gereksinim [`pixi`](https://pixi.sh) paket yöneticisidir; ROS 2 Jazzy dahil her şeyi proje klasörüne kurar
(yönetici izni, ayrı ROS kurulumu gerekmez).

Windows:

```bash
winget install prefix-dev.pixi
```

Linux (Ubuntu 22.04 / 24.04):

```bash
curl -fsSL https://pixi.sh/install.sh | sh
```

Sonra her iki sistemde:

```bash
git clone https://github.com/yasinkls16/ros2-timing-fault-resilience
```

```bash
pixi install
```

Birim testleri (29 test, ~1 s):

```bash
pixi run test
```

Tek bir gösterim koşusu (tam görev, dağıtık yerleşim, ~75 s; çıktı `results/runs/demo_distributed/`):

```bash
pixi run demo
```

Tüm deney paketi (~1 saat 50 dk; yarıda kesilirse kaldığı yerden sürer), QoS kıyaslaması ve analiz:

```bash
pixi run suite
```

```bash
pixi run qos-bench
```

```bash
pixi run analyze
```

RViz ile canlı izleme (`ros2 launch`):

```bash
pixi run build
```

```bash
pixi run launch mode:=distributed
```

`pixi run launch`, `ros2 launch r2g_bringup r2g.launch.py` komutunun sarmalayıcısıdır; aynı argümanları alır:
`mode:=central|distributed|split_edge|split_cloud`, `executor:=single|multi`, `rviz:=true|false`,
`guard:=true|false`, `link_delay_ms:=150`, `link_loss:=0.1`, `monitor_table:=true`.

Bir koşudan animasyon üretmek:

```bash
pixi run python scripts/render_gif.py results/runs/demo_distributed assets/demo.gif
```

**Platform notları**

- **Doğrulama durumu:** Her şey Windows 11'de çalıştırılıp doğrulandı (testler, deney paketi, colcon derlemesi,
  launch, RViz). **Ubuntu'da henüz denenmedi**; `pixi.toml` `linux-64` platformunu içerir ve Windows'a özgü
  kısımlar platform denetimi arkasındadır.
- **Ubuntu 22.04'ün kendi ROS 2'si (Humble) ile** çalıştırmak için kodda iki uyumluluk eki vardır (QoS olay
  modülünün eski adı ve `ROS_LOCALHOST_ONLY`); bu yol da denenmedi. Önerilen yol `pixi`dir.
- Windows'ta proje yolu boşluk içeriyorsa `ros2` komutu açılmaz ("failed to create process"); `pixi run launch`
  bu durumu aşar.
- E10 deneyindeki yüksek süreç önceliği Linux'ta yetki (`sudo` ya da `CAP_SYS_NICE`) ister.

## 8. Test, deney, metrik ve örnek çıktılar

- **Birim testleri:** `tests/test_algorithms.py` — dünya/ışın izleme, EKF, A*, harita, yol takibi, guard durum
  makinesi ve ağ modeli için 29 test, tümü geçiyor.
- **Metrikler:** görev başarısı ve süresi, çarpışma sayısı, en küçük engel açıklığı, uçtan uca döngü veri yaşı,
  kontrol periyodu jitter'ı, konum hatası, guard durum oranları, hata tespit/durdurma/toparlanma süreleri,
  duruş mesafesi, CPU ve bellek kullanımı, throughput ve kayıp.
- **Deney paketi:** [`scenarios/suite.yaml`](scenarios/suite.yaml) — 11 deney, 106 koşu; ayrıca 28 koşuluk QoS
  mikro-kıyaslaması. Özet tablo: [`results/summary.csv`](results/summary.csv), deney tabloları:
  [`results/tables/`](results/tables), şekiller: [`results/figures/`](results/figures).
- **Her koşunun çıktısı** (`results/runs/<deney>/<koşu>/`): `summary.json`, `timeline.png`, `trajectory.png`,
  `events.csv`, `params.yaml`. Düğüm başına ham CSV kayıtları (≈ 60 MB) depoya konmadı; `pixi run suite` ile
  yeniden üretilir.

### Başlıca sonuçlar

Ayrıntı, tablolar ve yorum: [`docs/rapor.md` §5–§6](docs/rapor.md#5-bulgular). Ölçümler tek bir Windows 11
dizüstü bilgisayarda alındı; E3–E8 tek tekrarlıdır.

**Yerleşim karşılaştırması (E1, hatasız, 3 tekrar)**

| Yerleşim | Döngü veri yaşı [ms] | Kontrol jitter p99 [ms] | CPU [%] | Bellek [MB] |
|---|---|---|---|---|
| Merkezi, tek iş parçacıklı executor | 32,0 ± 1,2 | 9,15 | 53 | 117 |
| Merkezi, çok iş parçacıklı executor | 130,6 ± 66,8 (1/3 başarısız) | 98,4 | 98 | 119 |
| Dağıtık (9 süreç) | 45,7 ± 9,0 | 1,84 | 54 | 676 |
| Robot + edge (20 ms hat) | 51,0 ± 19,1 | 1,79 | 60 | 749 |
| Robot + bulut (20 ms hat) | 106,3 ± 7,9 | 1,79 | 48 | 749 |

![E1](results/figures/E1_deployment.png)

**Düğüm çökmesi (E7)**

| Hata | Çarpışma | Tespit [ms] | Duruş mesafesi [m] | Görev |
|---|---|---|---|---|
| Kontrolcü çöktü | 0 | 157 (DDS olayı) | 0,43 | tamamlandı |
| Kontrolcü çöktü, guard yok | **6** | – | 4,73 | tamamlandı |
| Lokalizasyon çöktü | 0 | 300 (veri yaşı) | 0,62 | tamamlandı |
| Guard çöktü, sürücü gözcüsü yok | **1** | – | 4,52 | tamamlandı |
| Guard çöktü, sürücü gözcüsü var | 0 | – | 0,56 | tamamlandı |

![E7](results/figures/E7_node_crash.png)

**Diğer bulgular**

| Deney | Sonuç |
|---|---|
| E2 işlem yükü | 60 ms'lik algılama yükü tek süreçte kontrol jitter'ını 7 → 59 ms yapar, 120 ms'de görev başarısız; dağıtık yerleşimde etkisi yok (1,8 ms) |
| E3 / QoS kuyruk | Yavaş abonede `KEEP_LAST` 1 / 5 / 20 → işlenen tarama 49 / 451 / 1943 ms eski; RELIABLE ile BEST_EFFORT'un kayıp oranı aynı (%67,25) |
| E4 ağ gecikmesi | Kontrol döngüsü robottaysa 400 ms gecikmede görev tamam; ağ üstündeyse 200 ms'de 2,7 kat uzun, 400 ms'de duruyor. DDS Deadline 12 koşuda 0 olay üretti |
| E5 kayıp/kesinti | Robot+edge %60 kayıpta etkilenmiyor; robot+bulut %30'da 1,9 kat uzun, %60'ta başarısız |
| E6 bant genişliği | 64 kB FIFO kuyruk → 1,7 s gecikme, görev başarısız; 6 kB → 153 ms; öncelikli kuyruk → 91 ms |
| E8 saat kayması | Lidar saati 100 ms geride → konum hatası 4 kat; 100 ms ileride → harita güncellenmiyor, görev başarısız (çarpışma yok) |
| E9 DDS | Fast DDS (SHM/UDP) ve Cyclone DDS arasında bu iş yükünde zamanlama farkı ölçülmedi |
| E10 işlemci çekişmesi | Arka plan yükü görevi başarısız kılıyor; üç kritik sürece yüksek öncelik vermek sorunu gideriyor |
| E11 açılış keşfi | Fast DDS'te görev hemen başlarsa ilk plan 485 ms gecikiyor; Cyclone DDS'te 6,5 ms |

![E4](results/figures/E4_link_delay.png)

![Ağ gecikmesinde DEGRADED](assets/cloud_delay_degraded.gif)

## 9. Yol haritası ve İlerleme Günlüğü

**Kalan işler**

1. Beş üyenin CV'lerinin `cv/` klasörüne eklenmesi.
2. Projenin Ubuntu'da (pixi ile; isteğe bağlı olarak Humble ile) çalıştırılıp doğrulanması.
3. İsteğe bağlı: tek tekrarlı deneylerin (E3–E8) çoğaltılması; rapor §7'deki gelecek çalışma maddeleri.

| Tarih | Yapılan çalışma | Mevcut durum / sorun | Sonraki adım |
|---|---|---|---|
| 2026-11-15 | ROS 2 Jazzy ortamı kuruldu; simülatör, 9 düğüm, guard, ağ emülatörü, deney çalıştırıcı ve analiz betikleri yazıldı; birim testleri eklendi | Dört yerleşim kipinde görev çarpışmasız tamamlanıyor. Sorun: sert öldürülen süreçlerin bıraktığı Fast DDS paylaşımlı bellek artıkları sonraki koşuları bozdu; düzgün kapanış ve artık temizliği eklendi | Deney paketini koşturmak |
| 2026-11-15 | Deney paketi iki kez koşturuldu ve atıldı; nedenler bulundu ve giderildi: açılışta kilitlenen süreçler (sağlık denetimi + yeniden başlatma), zamanlayıcı çözünürlüğü kaybı (güç kısıtlamasından çıkış), kayıplı hatta tek seferlik hedef mesajının kaybı, görev başlangıcının keşfe göre kapılanması | 29 birim testi geçiyor; açılış keşfi ayrı bir deney (E11) olarak eklendi | Paketi üçüncü kez koşturmak |
| 2026-11-15 | 106 koşuluk paket ve QoS mikro-kıyaslaması tamamlandı; tablolar, şekiller, GIF'ler üretildi; raporun bulgular, tartışma ve sonuç bölümleri yazıldı; colcon derlemesi, `ros2 launch` ve RViz doğrulandı; Humble uyumluluk ekleri yapıldı | Tamamlandı. Sorun: `ros2` komutu boşluklu yolda açılmıyor → `pixi run launch` sarmalayıcısı eklendi. Ubuntu'da denenmedi; CV'ler eksik | CV'leri eklemek, Ubuntu'da doğrulamak |

## 10. Araştırma kaynakları ve referanslar

Açıklamalı kaynakça: [`references/README.md`](references/README.md) · BibTeX:
[`references/references.bib`](references/references.bib) · Teorik rapor: [`docs/rapor.md`](docs/rapor.md)
