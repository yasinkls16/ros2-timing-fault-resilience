# Sistem Mimarisi

Bu belge sistemin yapı taşlarını, aralarındaki veri akışını ve tasarım kararlarının gerekçelerini
anlatır. Deneysel sonuçlar ve kuramsal tartışma için [`rapor.md`](rapor.md) dosyasına bakın.

## 1. Düğümler ve veri akışı

Her kutu ayrı bir ROS 2 düğümüdür ve dağıtık kipte **ayrı bir işletim sistemi süreci** olarak çalışır.
Düğümler arasında paylaşılan bellek ya da ortak durum yoktur; tek bağ ROS 2 konularıdır.

```mermaid
flowchart LR
    subgraph ROBOT["Robot gövdesi (simülasyon)"]
        SIM["sim<br/>lidar · odometri · motor"]
    end
    subgraph OTONOMI["Otonomi zinciri"]
        PER["perception<br/>filtre · reflektör çıkarımı"]
        LOC["localization<br/>EKF"]
        MAP["mapping<br/>doluluk ızgarası"]
        PLN["planner<br/>A*"]
        CTL["controller<br/>Pure Pursuit, 20 Hz"]
        MIS["mission<br/>görev yürütücü"]
    end
    GRD["guard<br/>güvenlik bekçisi, 20 Hz"]
    MON["monitor<br/>tanılama"]

    SIM -- "/scan 10 Hz" --> PER
    SIM -- "/odom 50 Hz" --> LOC
    PER -- "/landmarks" --> LOC
    PER -- "/scan_filtered" --> MAP
    PER -- "/front_clearance" --> CTL
    LOC -- "/pose 25 Hz" --> MAP
    LOC -- "/pose" --> PLN
    LOC -- "/pose" --> CTL
    LOC -- "/pose" --> MIS
    MIS -- "/goal" --> PLN
    MAP -- "/map 2 Hz" --> PLN
    PLN -- "/plan 1 Hz" --> CTL
    CTL -- "/cmd_vel_nav" --> GRD
    SIM -. "/scan (ham, bağımsız kanal)" .-> GRD
    LOC -. "/pose (kovaryans)" .-> GRD
    GRD == "/cmd_vel" ==> SIM
    OTONOMI -. "/heartbeat" .-> MON
    GRD -. "/heartbeat" .-> MON
    MON -- "/diagnostics" --> OUT(("operatör"))
```

| Düğüm | Paket | Görev | Durum bilgisi | Çökünce ne olur? |
|---|---|---|---|---|
| `sim` | `r2g_sim` | Robot kinematiği, 360° lidar, kayan tekerlek odometrisi, hareketli engel | dünya durumu | (fiziksel dünyayı temsil eder; hata enjekte edilmez) |
| `perception` | `r2g_core` | Medyan filtre, reflektör çıkarımı, ön açıklık | yok | Konum yalnızca odometriyle sürer, belirsizlik büyür → guard hızı düşürür |
| `localization` | `r2g_core` | Odometri + reflektör EKF füzyonu (gecikmiş ölçüm destekli) | poz + kovaryans (**checkpoint**) | Komut verisi bayatlar → guard durdurur; yeniden başlayınca checkpoint'ten devam eder |
| `mapping` | `r2g_core` | Log-odds doluluk ızgarası | harita (yeniden kurulur) | Son harita planlayıcıda kalır; yeni engeller yalnızca guard'ın yakınlık sınırıyla karşılanır |
| `planner` | `r2g_core` | A* + görüş hattı kısaltma, 1 Hz yeniden planlama | yok | Son plan kontrolcüde kalır; yeni hedefte robot bekler |
| `controller` | `r2g_core` | Regulated Pure Pursuit | yok | Komut akışı kesilir → guard durdurur |
| `guard` | `r2g_core` | Tazelik denetimi, yakınlık sınırı, kademeli bozulma | durum makinesi | Motor sürücüsü gözcüsü (`cmd_timeout_ms`) devreye girer |
| `mission` | `r2g_core` | Yol noktası sıralayıcı | ilerleme (**checkpoint**) | Son hedef geçerli kalır; yeniden başlayınca kaldığı yol noktasından sürer |
| `monitor` | `r2g_core` | Konu hızı/yaşı/jitter, düğüm canlılığı | yok | Yalnızca gözlem kaybı |
| `link` | `r2g_chaos` | Ağ bağlantısı emülatörü (yalnızca bölünmüş kiplerde) | kuyruk | – |

## 2. Konular ve QoS seçimleri

| Konu | Tip | Hız | QoS | Gerekçe |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz | BEST_EFFORT, KEEP_LAST 5 (abone: 1) | Periyodik sensör verisi: kaybolan örnek bir sonrakiyle telafi edilir; **eski tarama yeniden gönderilmeye değmez** |
| `/odom` | `nav_msgs/Odometry` | 50 Hz | BEST_EFFORT, KEEP_LAST 10–20 | Yüksek hızlı akış; EKF artımları mutlak pozlardan hesapladığı için tek tük kayıp birikmez |
| `/scan_filtered`, `/landmarks`, `/front_clearance` | LaserScan / PoseArray / Range | 10 Hz | BEST_EFFORT, KEEP_LAST 1–5 | Girdi taramasının zaman damgasını korur |
| `/pose` | `PoseWithCovarianceStamped` | 25 Hz | BEST_EFFORT, KEEP_LAST 1–10 | Kontrol için yalnızca en güncel poz anlamlıdır |
| `/map` | `nav_msgs/OccupancyGrid` | 2 Hz | RELIABLE, TRANSIENT_LOCAL, KEEP_LAST 1 | Büyük ve seyrek; **geç katılan/yeniden başlayan** planlayıcı son haritayı hemen alır |
| `/goal` | `PoseStamped` | olay | RELIABLE, TRANSIENT_LOCAL, KEEP_LAST 1 | Kaybolmamalı; yeniden başlayan planlayıcı güncel hedefi görür |
| `/plan` | `nav_msgs/Path` | 1 Hz | RELIABLE, TRANSIENT_LOCAL, KEEP_LAST 1 | Yeniden başlayan kontrolcü son planla hemen devam eder |
| `/cmd_vel_nav` | `TwistStamped` | 20 Hz | BEST_EFFORT, KEEP_LAST 1, **DEADLINE 100 ms**, **LIVELINESS 400 ms** | Akışın kesildiğini ara katmanın kendisi bildirsin (QoS olayı) |
| `/cmd_vel` | `TwistStamped` | 20 Hz | BEST_EFFORT, KEEP_LAST 1 | Aktüatöre her zaman en son komut |
| `/heartbeat` | `std_msgs/Header` | 5 Hz × düğüm | BEST_EFFORT | Düğüm canlılığı (hangi düğümün öldüğünü yerelleştirmek için) |
| `/diagnostics` | `DiagnosticArray` | 1 Hz | RELIABLE | Standart ROS tanılama arayüzü |
| `/chaos/cmd` | `std_msgs/String` (JSON) | olay | RELIABLE | Deney sırasında hata enjeksiyonu ve düzgün kapanış |

**Temel ilke:** kontrol döngüsündeki periyodik veriler için *tazelik bütünlükten önemlidir* → BEST_EFFORT + sığ
kuyruk. Seyrek ve durum taşıyan veriler (harita, hedef, plan) için *teslim ve geç katılana aktarım* önemlidir →
RELIABLE + TRANSIENT_LOCAL. Bu ayrımın deneysel gerekçesi raporun E3 ve QoS kıyaslama bölümlerindedir.

## 3. Veri kökeni damgalama (provenance stamping)

Her mesajın `header.stamp` alanı mesajın *yayınlandığı* anı değil, içeriğinin **türediği ölçüm anını** taşır:

```mermaid
sequenceDiagram
    participant S as sim (sensör)
    participant L as localization
    participant C as controller
    participant G as guard
    participant A as sim (motor)
    S->>L: /odom  stamp = t₀ (ölçüm anı)
    L->>C: /pose  stamp = t₀ (korunur)
    C->>G: /cmd_vel_nav  stamp = t₀ (korunur)
    Note over G: yaş = şimdi − t₀ > eşik ise<br/>DEGRADED / SAFE_STOP
    G->>A: /cmd_vel  stamp = t₀
    Note over A: şimdi − t₀ = uçtan uca<br/>ölçüm→aktüatör veri yaşı
```

Böylece zincirin her noktasında `şimdi − stamp` doğrudan **uçtan uca veri yaşını** (data age) verir; ayrı bir izleme
altyapısı gerekmez. Bedeli: yaş karşılaştırması düğümlerin saatlerinin senkron olmasını varsayar (bkz. rapor, E8).

## 4. Güvenlik bekçisi (guard)

```mermaid
stateDiagram-v2
    [*] --> SAFE_STOP: açılış (fail-safe)
    SAFE_STOP --> DEGRADED: durdurma koşulu yok,<br/>1 sn kesintisiz
    DEGRADED --> NOMINAL: uyarı koşulu yok,<br/>1 sn kesintisiz
    NOMINAL --> DEGRADED: veri yaşlanıyor / komut gecikti /<br/>konum belirsiz / DDS QoS olayı
    DEGRADED --> SAFE_STOP: akış kesildi / veri bayat /<br/>konum kayıp / lidar yok
    NOMINAL --> SAFE_STOP: (aynı koşullar, anında)
```

| Durum | Çıkış | Tetikleyen koşullar (varsayılan eşikler) |
|---|---|---|
| NOMINAL | kontrolcü komutu (yakınlık sınırı uygulanır) | – |
| DEGRADED | v ≤ 0,35 m/s, ω ≤ 0,8 rad/s | komut varışı > 200 ms · komut veri yaşı > 300 ms · tarama yaşı > 350 ms · σ_konum > 0,45 m · DDS deadline/liveliness olayı |
| SAFE_STOP | v = 0, ω = 0 | komut varışı > 450 ms · komut veri yaşı > 700 ms · tarama varışı > 450 ms · tarama yaşı > 800 ms · σ_konum > 1,2 m |

Üç bağımsız hata dedektörü birlikte çalışır:

1. **Varış gözcüsü** (arrival watchdog) – "mesaj geliyor mu?" Yerel monoton saatle ölçülür, saat senkronuna bağlı değildir. Çökme ve kesintiyi yakalar; *düzenli gelen ama eski* veriyi göremez.
2. **Veri yaşı denetimi** – "gelen veri taze mi?" Zaman damgasına bakar. Sabit gecikmeyi ve zincirin *herhangi bir* halkasındaki takılmayı yakalar; saat kaymasına duyarlıdır.
3. **DDS QoS olayları** (Deadline, Liveliness) – ara katman tarafından üretilir, uygulama kodu gerektirmez; ama yalnızca varış düzenini görür.

**Yakınlık sınırlayıcı:** guard ham `/scan` verisini algılama zincirinden bağımsız dinler ve robotun önündeki
koridorda en yakın engele göre hızı fren mesafesiyle sınırlar:
`v ≤ √(2·a_fren·(d − d_marj − v·t_tepki))`. Algılama, haritalama ya da planlama çökse bile bu sınır çalışır.

**Savunma derinliği:** guard'ın kendisi de çökebilir. Bu yüzden motor sürücüsünde (simülatörde `cmd_timeout_ms`)
ayrı bir komut zaman aşımı bulunur; gerçek robotlarda bu genellikle mikrodenetleyicideki donanım gözcüsüdür.

## 5. Yerleşim (deployment) seçenekleri

Aynı düğüm sınıfları dört farklı biçimde yerleştirilebilir (`r2g_bringup/deploy.py`):

```mermaid
flowchart TB
    subgraph C["central — tek süreç"]
        c1["sim + perception + localization + mapping +<br/>planner + controller + guard + mission + monitor<br/>(tek executor)"]
    end
    subgraph D["distributed — süreç başına bir düğüm, tek makine"]
        d1[sim] --- d2[perception] --- d3[localization] --- d4[mapping] --- d5[planner] --- d6[controller] --- d7[guard]
    end
    subgraph E["split_edge — kontrol döngüsü robotta kapanır"]
        direction LR
        e1["ROBOT: sim, localization,<br/>controller, guard, mission"]
        e2["EDGE: perception,<br/>mapping, planner"]
        e1 <-- "kablosuz hat (link):<br/>↑ scan, pose, goal<br/>↓ landmarks, plan, clearance" --> e2
    end
    subgraph F["split_cloud — kontrol döngüsü ağ üstünden kapanır"]
        direction LR
        f1["ROBOT: sim, guard"]
        f2["EDGE: perception, localization, mapping,<br/>planner, controller, mission"]
        f1 <-- "kablosuz hat (link):<br/>↑ scan, odom<br/>↓ cmd_vel_nav, pose" --> f2
    end
```

Bölünmüş kiplerde robot–edge arasındaki konular `link` düğümünden geçer. Bu düğüm konuları seri hale getirilmiş
(raw) biçimde alır ve yön başına şu modeli uygular: **bant genişliği kuyruğu → gecikme + jitter → kayıp / kesinti**.
Linux'taki `tc netem`'in uygulama katmanı karşılığıdır; her platformda aynı çalışır ve deney sırasında anlık
ayarlanabilir.

## 6. Hata dayanıklılığı mekanizmaları

| Mekanizma | Nerede | Hangi hataya karşı |
|---|---|---|
| Süreç yalıtımı | dağıtık yerleşim | Bir düğümün çökmesi/takılması diğerlerinin adres alanını ve zamanlamasını etkilemez |
| Otomatik yeniden başlatma | `launch` (`respawn=True`), deney çalıştırıcı | Geçici çökmeler |
| Durum kontrol noktası (checkpoint) | `localization`, `mission` | Yeniden başlayan düğümün baştan başlaması (poz kaybı, görevin sıfırlanması) |
| TRANSIENT_LOCAL konular | `/map`, `/goal`, `/plan` | Yeniden başlayan düğümün güncel durumu beklemesi |
| Gecikmiş ölçüm desteği | EKF (odometri tamponu) | Algılama/ağ gecikmesi nedeniyle eski ölçümün yanlış ana uygulanması |
| Zaman eşleştirme toleransı | `mapping` | Poz–tarama zaman uyumsuzluğunda haritanın bozulması |
| Kademeli bozulma | `guard` | Kısmi veri kaybında gereksiz tam duruş ya da kontrolsüz devam |
| Bağımsız güvenlik kanalı | `guard` ← ham `/scan` | Algılama–haritalama–planlama zincirinin çökmesi |
| Sürücü gözcüsü | `sim` (`cmd_timeout_ms`) | Guard'ın çökmesi |
| Açılış sağlık kontrolü | deney çalıştırıcı | Açılışta takılan düğüm |
| Düzgün kapanış + SHM temizliği | `/chaos/cmd shutdown`, çalıştırıcı | Sert öldürülen süreçlerin bıraktığı paylaşımlı bellek artıklarının sonraki çalışmaları yavaşlatması |

## 7. Ölçüm altyapısı

Her düğüm kendi `results/runs/<koşu>/<düğüm>.csv` dosyasına olay satırları yazar
(`t_ns, event, key, stamp_ns, value, extra`). Yazım tamponludur ve saniyede dört kez diske boşaltılır; böylece
ölçüm, ölçülen kontrol döngüsünü disk G/Ç'sine bağlamaz. Deney çalıştırıcısı ek olarak süreç başına CPU/bellek
kullanımını (`resources.csv`) ve hata enjeksiyonu anlarını (`events.csv`) kaydeder.
`scripts/r2g_analysis.py` bu dosyalardan `summary.json`, `timeline.png` ve `trajectory.png` üretir.

Canlı izleme için:

```bash
ros2 topic echo /diagnostics          # konu hızı, veri yaşı, jitter, düğüm canlılığı
ros2 topic echo /guard/state          # guard durum geçişleri ve nedenleri
pixi run launch monitor_table:=true rviz:=false   # terminalde saniyelik tablo
```
