# Distributed ROS 2 Robotics with Timing and Fault Resilience
## Teorik Rapor — Araştırma ve Karşılaştırmalı Analiz

**Ders:** Robot Tasarımı ve Uygulamaları (2026–2027) · **Konu No:** 24 · **Alan:** Distributed Robotics & Real-Time Systems
**Grup:** G02 — Fatih Soyer, Batuhan Özdemir, Yusuf Pehlivan, Yasin Can Keleş, Eren Bozacı

> Bu rapordaki bütün sayılar, bu depodaki kodun `scenarios/suite.yaml` ile tanımlı deney paketi çalıştırılarak
> üretilmiştir. Ham ölçümler `results/runs/`, özet tablolar `results/tables/`, şekiller `results/figures/`
> altındadır; `pixi run suite && pixi run analyze` komutlarıyla yeniden üretilebilir.

---

## İçindekiler

1. [Giriş ve problem tanımı](#1-giriş-ve-problem-tanımı)
2. [Kuramsal arka plan](#2-kuramsal-arka-plan)
3. [Sistem tasarımı ve gerekçeleri](#3-sistem-tasarımı-ve-gerekçeleri)
4. [Deney düzeneği](#4-deney-düzeneği)
5. [Bulgular](#5-bulgular)
6. [Tartışma](#6-tartışma)
7. [Sonuç ve gelecek çalışma](#7-sonuç-ve-gelecek-çalışma)
8. [Kaynaklar](#8-kaynaklar)

---

## 1. Giriş ve problem tanımı

Otonom bir mobil robotun yazılımı tek bir program değildir: algılama (perception), konum kestirimi
(localization), haritalama (mapping), planlama (planning) ve kontrol (control) bileşenleri ayrı düğümler olarak,
çoğu zaman ayrı süreçlerde ve bazen ayrı bilgisayarlarda çalışır. ROS 2 bu parçaları yayıncı–abone iletişimiyle
birbirine bağlar [1]. Tek bir bilgisayarda, yük yokken ve ağ kusursuzken böyle bir sistem "çalışır" görünür. Asıl
mühendislik problemi, ideal koşullar bozulduğunda ortaya çıkar:

- Bir bileşen işlem yükü altında **gecikirse**, zincirin sonundaki kontrol komutu ne kadar eski bir ölçüme dayanır?
- Robot ile uzak bilgisayar arasındaki **bağlantı yavaşlar, paket kaybeder ya da kesilirse** robot ne yapar?
- Bir düğüm **çöker ve yeniden başlarsa** görev kaldığı yerden sürebilir mi, yoksa robot kontrolsüz mü kalır?
- Bileşenlerin **saatleri birbirinden kayarsa** sensör füzyonu ve tazelik denetimi nasıl etkilenir?
- Ara katmanın sunduğu QoS ayarları (*Reliability*, *History*, *Deadline*, *Liveliness*) kâğıt üstünde vaat
  ettiğini pratikte de verir mi?

Bu projede bu soruları tek bir birleşik görev üzerinde inceledik: bir fabrika/depo ortamında, haritada olmayan
engeller ve hareketli bir yük arabası varken yol noktalarını sırayla ziyaret eden otonom bir mobil robot.
Sistemi dört farklı yerleşimde (tek süreç, çok süreç, robot+edge, robot+bulut) çalıştırdık; işlem yükü, ağ
gecikmesi, paket kaybı, bant genişliği kısıtı, düğüm çökmesi, sensör kesintisi ve saat kayması enjekte ettik;
her koşuda gecikme, jitter, kaynak kullanımı, görev başarısı ve güvenlik ölçütlerini kaydettik.

Çalışmanın ana tezi şudur: **mimari tasarım, mesajlaşma, zamanlama, tanılama ve hata yönetimi ayrı konular
değil, tek bir mühendislik probleminin yüzleridir.** Bir QoS ayarı zamanlama davranışını, zamanlama davranışı
hata tespitini, hata tespiti ise robotun fiziksel güvenliğini belirler.

### 1.1 Kapsam

| Kapsam içinde | Kapsam dışında |
|---|---|
| ROS 2 Jazzy üzerinde 9 düğümlü tam otonomi zinciri | Fizik motoru tabanlı (Gazebo/Isaac) dinamik simülasyon |
| Dört yerleşim seçeneği ve aralarındaki ölçümlü karşılaştırma | Gerçek donanım ve gerçek kablosuz ağ |
| Uygulama katmanında ağ emülasyonu (gecikme, jitter, kayıp, bant genişliği, kesinti) | Çekirdek düzeyi `tc netem`, gerçek çok-makineli kurulum |
| Süreç düzeyinde hata enjeksiyonu (öldürme, dondurma, yeniden başlatma) | Bizans hataları, güvenlik (security) saldırıları |
| Güvenlik bekçisi, kademeli bozulma, checkpoint ile toparlanma | Sertifikasyon düzeyinde işlevsel güvenlik (ISO 13849, IEC 61508) |
| Fast DDS ve Cyclone DDS karşılaştırması | `PREEMPT_RT` çekirdeği ile sert gerçek zaman (hard real-time) |

---

## 2. Kuramsal arka plan

### 2.1 ROS 2 mimarisi ve DDS

ROS 2, iletişimi kendi protokolüyle değil, endüstri standardı **Data Distribution Service (DDS)** üzerine kurar
[1], [4]. Katmanlar yukarıdan aşağıya şöyledir: uygulama düğümü → istemci kütüphanesi (`rclcpp`/`rclpy`) → `rcl`
→ `rmw` (ROS middleware arayüzü) → DDS uygulaması (Fast DDS, Cyclone DDS, …) → taşıma (UDP, paylaşımlı bellek).
`rmw` soyutlaması sayesinde DDS uygulaması bir ortam değişkeniyle (`RMW_IMPLEMENTATION`) değiştirilebilir; E9
deneyinde bunu kullandık.

DDS'in tel protokolü **RTPS**'tir (Real-Time Publish-Subscribe) [5]. Merkezi bir aracı (broker / ROS 1'deki
`roscore`) yoktur: katılımcılar birbirini **keşif** (discovery) protokolüyle bulur, her yayıncı–abone çifti QoS
uyumluluğu sağlanırsa doğrudan eşleşir. Bu tasarımın iki önemli sonucu vardır:

1. **Tek hata noktası yoktur** — bir düğümün çökmesi diğerlerinin iletişimini bozmaz. Çökme ve yeniden başlatma
   deneylerimiz (E7) bu özelliğe dayanır.
2. **Keşif bir maliyettir** — yeni katılan her düğüm, mevcut tüm katılımcılarla uç nokta bilgisi alışverişi yapar.
   Açılış süresi ve yeniden başlama sonrası toparlanma süresi bundan etkilenir (bkz. §5.7 ve §6.5).

Aynı makinedeki süreçler arasında Fast DDS varsayılan olarak **paylaşımlı bellek (SHM)** taşımasını kullanır;
bu, büyük mesajlarda UDP'ye göre kopyalamayı azaltır ama süreçler arasında ortak kaynak (segmentler, port
kilitleri) yaratır. Bu ortak kaynağın hata dayanıklılığı açısından beklenmedik bir yan etkisini §6.5'te
tartışıyoruz.

### 2.2 Quality of Service (QoS) politikaları

DDS'te her yayıncı ve abone bir QoS profili taşır [4], [6]. Projede kullandığımız politikalar:

| Politika | Seçenekler | Kuramsal vaat |
|---|---|---|
| **Reliability** | `BEST_EFFORT` / `RELIABLE` | RELIABLE: kaybolan örnekler yeniden gönderilir (heartbeat + ACKNACK). BEST_EFFORT: gönder ve unut |
| **History** + **Depth** | `KEEP_LAST(N)` / `KEEP_ALL` | Her uçta en fazla N örnek tutulur; yenisi gelince en eskisi atılır |
| **Durability** | `VOLATILE` / `TRANSIENT_LOCAL` | TRANSIENT_LOCAL: yayıncı son N örneği saklar, geç katılan aboneye iletir |
| **Deadline** | süre | Ardışık iki örnek arasındaki süre bunu aşarsa her iki uca "deadline missed" olayı bildirilir |
| **Liveliness** + lease | `AUTOMATIC` / `MANUAL_BY_TOPIC`, süre | Yayıncı lease süresi içinde "yaşıyorum" sinyali vermezse aboneye "liveliness lost" bildirilir |
| **Lifespan** | süre | Bundan eski örnekler aboneye teslim edilmez |

**Uyumluluk (Request vs. Offered).** Eşleşme ancak yayıncının *sunduğu* düzey abonenin *istediğini* karşılıyorsa
kurulur: BEST_EFFORT yayıncı ile RELIABLE abone eşleşmez; yayıncının deadline'ı aboneninkinden uzunsa eşleşmez
[6]. Uyumsuzluk hata vermez, **sessizce veri akmaz** — dağıtık sistemlerde en sık yapılan yapılandırma
hatalarından biridir. Sistemimizde kontrolcü 100 ms deadline *sunar*, guard 150 ms *ister*; bölünmüş yerleşimde
araya giren bağlantı emülatörünün de aynı sözleşmeyi sunması gerekti (bkz. `r2g_chaos/link_emulator.py`).

**Vaat ile gerçek arasındaki fark nerede doğar?** Kuramsal tanımlar tek tek politikaları anlatır; gerçek davranış
ise politikaların *birleşiminden* ve uygulamanın veriyi tüketme hızından çıkar:

- `RELIABLE` "her örnek teslim edilir" demez; "**geçmiş kuyruğunda hâlâ duran** örnekler teslim edilir" der.
  `KEEP_LAST(N)` ile birleştiğinde yavaş bir abonede kuyruk taşar ve eski örnekler yine atılır.
- Derin kuyruk "veri kaybetmem" güvencesi gibi görünür; ama abone yayıncıdan yavaşsa kuyruk dolu kalır ve
  işlenen her örnek **N periyot eskidir**. Kontrol için bu, kayıptan daha zararlıdır.
- `Deadline` örneklerin **varış aralığını** denetler, **içeriğin tazeliğini** değil. Sabit gecikmeli bir hattan
  düzenli aralıklarla gelen 400 ms eski komutlar deadline'ı hiç ihlal etmez.

Bu üç iddiayı E3, E4 ve QoS mikro-kıyaslama deneyleriyle sınadık (§5.3, §5.4, §5.11).

### 2.3 Gerçek zamanlı zamanlama (Real-Time Scheduling)

Gerçek zamanlı sistemde doğruluk yalnızca sonucun değerine değil, **zamanına** da bağlıdır. Klasik model
periyodik görevlerdir: $\tau_i$ görevi her $T_i$ sürede bir serbest kalır, en kötü yürütme süresi $C_i$'dir ve
$D_i$ son teslim zamanından önce bitmelidir. Liu ve Layland [10], sabit öncelikli *Rate Monotonic* zamanlamada
$n$ görevin zamanlanabilir olması için yeterli koşulu vermiştir:

$$U = \sum_{i=1}^{n} \frac{C_i}{T_i} \;\le\; n\left(2^{1/n}-1\right)$$

($n\to\infty$ için sınır $\ln 2 \approx 0{,}69$). Dinamik öncelikli EDF'de sınır $U \le 1$'dir. Bu sonuçlar
**önalımlı (preemptive)** zamanlama varsayar: yüksek öncelikli görev hazır olduğunda düşük öncelikliyi keser.

**ROS 2 executor'ı bu modele uymaz.** Bir executor, hazır geri çağrımları (zamanlayıcı, abonelik, servis)
**önalımsız** olarak sırayla çalıştırır [11]. Tek iş parçacıklı executor'da uzun süren bir geri çağrım, aynı
executor'daki tüm diğerlerini — öncelikleri ne olursa olsun — bekletir (*head-of-line blocking*). Casini ve
ark. [11] ile Tang ve ark. [12] bu davranışın yanıt süresi analizini çıkarmış; Blass ve ark. [13] executor'ın
açlığa (starvation) yol açmadığını ama gecikmeyi büyüttüğünü göstermiştir. Pratik sonuç: 20 Hz'lik kontrol
döngüsü ile 120 ms süren algılama geri çağrımı aynı executor'da ise kontrol periyodu 50 ms'den 120 ms'ye kadar
uzayabilir. E2 deneyi tam olarak bunu ölçer.

Çözüm yolları ve bu projede denenenler:

| Yaklaşım | Mekanizma | Bu projede |
|---|---|---|
| Çok iş parçacıklı executor | Geri çağrımlar iş parçacığı havuzuna dağıtılır | Denendi (E1, E2). `rclpy`'de **GIL** nedeniyle gerçek paralellik yok; ek kilitlenme yükü var |
| Süreç ayrımı | Her düğüm kendi sürecinde, kendi executor'ında | Ana yaklaşım: "dağıtık" yerleşim |
| İşletim sistemi önceliği | Kritik süreçlere yüksek öncelik (`SCHED_FIFO` / Windows öncelik sınıfı) | Denendi (E10) |
| Çekirdek ayırma (affinity) | Kritik süreçleri ayrı çekirdeğe sabitleme | Denendi (E10, kısıt olarak) |
| Gerçek zaman çekirdeği | `PREEMPT_RT`, bellek kilitleme, önceden ayırma | Kapsam dışı |

**Jitter** için iki ayrı ölçüt kullandık: (i) *kontrol periyodu sapması* — kontrolcünün ardışık iki çalışması
arasındaki sürenin nominal 50 ms'den mutlak farkı; (ii) *varış jitter'ı* — bir konunun ardışık mesajları
arasındaki sürenin standart sapması.

### 2.4 Uçtan uca zamanlama: tepki süresi ve veri yaşı

Bir neden–sonuç zincirinde (sensör → algılama → kestirim → kontrol → aktüatör) iki farklı uçtan uca ölçüt
tanımlanır [14]:

- **Tepki süresi (reaction time):** dış dünyadaki bir değişikliğin aktüatöre yansıması için geçen en uzun süre.
- **Veri yaşı (data age):** aktüatöre uygulanan komutun dayandığı ölçümün, uygulanma anındaki yaşı.

Kontrol kararlılığı ve güvenlik için belirleyici olan veri yaşıdır: robot $v$ hızıyla giderken $\Delta t$ yaşındaki
bir konuma göre verilen komut, gerçekte $v\,\Delta t$ kadar ileride uygulanır. $v = 1$ m/s ve $\Delta t = 0{,}4$ s
için bu 40 cm'dir — dar bir koridorda çarpışma demektir.

Zincirdeki her halka kendi periyoduyla **örnekleyerek** çalışıyorsa (zamanlayıcı tetiklemeli), halkalar arası
bekleme süreleri toplanır. Bizim zincirimiz için kaba üst sınır:

$$\text{yaş}_{\max} \approx \underbrace{T_{\text{poz}}}_{40\text{ ms}} + \underbrace{T_{\text{kontrol}}}_{50\text{ ms}} + \underbrace{T_{\text{guard}}}_{50\text{ ms}} + \sum \text{işlem} + \sum \text{iletim}$$

ve ortalama bunun kabaca yarısıdır. Periyodik görevlerin **faz farkı** her çalıştırmada farklı olduğundan, aynı
yapılandırmanın iki koşusu arasında ortalama veri yaşı on milisaniyeler düzeyinde değişebilir; bu yüzden
karşılaştırmalı deneyleri tekrarlı yaptık ve dağılımı (p95, maks) raporladık.

Veri yaşını ölçmek için `ros2_tracing` [15] gibi çekirdek izleme araçları yerine **veri kökeni damgalama**
kullandık: her mesajın zaman damgası, türediği ölçümün anıdır ve zincir boyunca korunur (§3.2).

### 2.5 Zaman senkronizasyonu

Dağıtık bir sistemde "şimdi" tek değildir [16]. Her bilgisayarın saati farklı bir kayma (offset) ve sürüklenme
(drift) taşır. Tipik bir kuvars osilatör 20–100 ppm sürüklenir; yani senkronizasyon olmadan iki saat arasındaki
fark saatte 0,1–0,4 saniyeye ulaşabilir. Çözümler:

| Yöntem | Tipik doğruluk | Not |
|---|---|---|
| NTP [17] | LAN'da 0,1–1 ms, WAN'da 1–50 ms | Yazılım zaman damgası; kablosuz bağlantıda asimetrik gecikmeden etkilenir |
| PTP / IEEE 1588 [18] | < 1 µs (donanım damgası ile) | Ağ kartı desteği gerekir; çok sensörlü araçlarda standart |
| Donanım tetikleme | ~µs | Sensörler ortak tetik sinyaliyle örneklenir |

Saat kaymasının robot yazılımındaki etkisi iki yerde ortaya çıkar:

1. **Füzyon hatası.** İki sensörün ölçümleri zaman damgalarına göre hizalanır. Damgalar $\delta$ kadar kaymışsa
   hareket halindeki robotta konum hatası $\approx v\,\delta$, yön hatası $\approx \omega\,\delta$ olur.
   $v = 1$ m/s, $\omega = 1{,}5$ rad/s ve $\delta = 100$ ms için: 10 cm ve 8,6°.
2. **Tazelik denetiminin körleşmesi.** "Veri yaşı" iki farklı saatin farkıdır. Kaynak saati geride ise taze veri
   eski görünür (yanlış alarm); ileride ise bayat veri taze görünür (**kaçırılan hata**). Bu yüzden guard'da saat
   senkronuna bağlı olmayan *varış gözcüsünü* yaş denetiminin yanında ayrıca tuttuk.

E8 deneyinde lidar saatini odometri saatine göre ±100 ve ±250 ms kaydırarak bu iki etkiyi ölçtük.

### 2.6 Dağıtık sistemlerde hata toleransı

Avižienis ve ark. [19] sınıflamasına göre **hata (fault)** bir kusurdur, **yanılgı (error)** sistemin hatalı iç
durumudur, **arıza (failure)** ise hizmetin dışarıdan gözlenen sapmasıdır. Hata toleransının amacı hataları yok
etmek değil, yanılgının arızaya dönüşmesini engellemektir. Dört temel adım vardır ve sistemimizde her birinin
karşılığı bulunur:

| Adım | Tanım | Bu projede |
|---|---|---|
| Hata tespiti (detection) | Yanılgının varlığını fark etmek | Varış gözcüsü, veri yaşı, DDS deadline/liveliness, heartbeat |
| Yerelleştirme (isolation) | Hangi bileşenin arızalı olduğunu bulmak | `monitor`: düğüm başına heartbeat, konu başına hız/yaş → `/diagnostics` |
| Sınırlama (containment) | Yanılgının yayılmasını durdurmak | Süreç yalıtımı; guard'ın bayat komutu aktüatöre geçirmemesi |
| Toparlanma (recovery) | Doğru hizmete dönmek | Yeniden başlatma, checkpoint, TRANSIENT_LOCAL konular, histerezisli geri dönüş |

**Hata dedektörlerinin temel sınırı.** Asenkron bir sistemde çökmüş bir süreç, çok yavaş bir süreçten
ayırt edilemez; dedektörler zaman aşımına dayanır ve bu yüzden "güvenilmez"dir [20]. Zaman aşımı kısa tutulursa
tespit hızlanır ama **yanlış alarm** artar; uzun tutulursa yanlış alarm azalır ama robot hata anından sonra daha
uzun süre **kontrolsüz** gider. Bu ödünleşim kaçınılmazdır ve eşik seçimi bir mühendislik kararıdır. Bizim
seçimimiz (komut varışı için 200 ms uyarı / 450 ms durdurma) 20 Hz'lik akışta sırasıyla 4 ve 9 ardışık kayıp
mesaja karşılık gelir; durdurma eşiğinde robotun kat edeceği yol en fazla $1\text{ m/s} \times 0{,}45\text{ s} = 45$ cm'dir.

**Kademeli bozulma (graceful degradation).** Tek bir "çalış / dur" kararı yerine ara kademeler tanımlamak,
kısmi hatalarda görevin sürmesini sağlar: veri yaşlanmaya başladığında ya da konum belirsizliği arttığında hız
düşürülür; böylece hem fren mesafesi kısalır hem de sistem tam durmadan toparlanma şansı bulur. Buna karşılık
bazı hatalarda (lidar yok, komut akışı kesik) tek güvenli davranış durmaktır (*fail-safe*). Bir mobil robot için
güvenli durum "durmak"tır; bu, uçak gibi *fail-operational* gerektiren sistemlere göre önemli bir kolaylıktır.

**Savunma derinliği.** Güvenlik mekanizmasının kendisi de arızalanabilir. Bu yüzden katmanlar bağımsız
olmalıdır: guard ayrı bir süreçtir, ham sensörü algılama zincirinden bağımsız dinler ve onun da altında motor
sürücüsünde ayrı bir komut zaman aşımı bulunur.

**Bilinçli hata enjeksiyonu.** Dayanıklılık iddiası, hatalar gerçekten enjekte edilip sistemin tepkisi
ölçülmeden doğrulanamaz; *chaos engineering* yaklaşımının özü budur [23]. Bu projedeki deney çalıştırıcısı
süreçleri belirli anlarda öldürür, dondurur, yeniden başlatır; ağ parametrelerini ve sensör davranışını
çalışma anında değiştirir.

### 2.7 Ağ davranışı: gecikme, jitter, kayıp, bant genişliği

Robot ile uzak bilgisayar arasındaki kablosuz bağlantı dört biçimde bozulur: sabit **gecikme**, gecikmenin
değişkenliği (**jitter**), **paket kaybı** ve sınırlı **bant genişliği**. Sonuncusu en sinsi olanıdır: talep
kapasiteyi aşarsa paketler bir kuyrukta birikir ve gecikme, **kuyruk boyu / hat hızı** kadar büyür. Büyük
kuyruklar kaybı azaltır ama gecikmeyi saniyeler düzeyine çıkarır; bu olgu *bufferbloat* olarak bilinir [21].
Kontrol verisi için doğru davranış tam tersidir: küçük kuyruk (eskiyi at), ve kritik akışların
**önceliklendirilmesi**. E6 deneyi bu üç seçeneği (büyük FIFO, küçük FIFO, öncelikli küçük kuyruk) karşılaştırır.

Linux'ta bu bozulmalar çekirdek düzeyinde `tc netem` ile enjekte edilir [22]. Geliştirme ortamımız Windows
olduğundan aynı modeli uygulama katmanında, bir ROS 2 düğümü olarak gerçekledik (§3.5).

---

## 3. Sistem tasarımı ve gerekçeleri

Ayrıntılı diyagramlar için: [`mimari.md`](mimari.md).

### 3.1 Düğümler ve sorumluluk ayrımı

Sistem dokuz düğümden oluşur: `sim` (robot gövdesi ve sensörler), `perception`, `localization`, `mapping`,
`planner`, `controller`, `guard`, `mission`, `monitor`. Bölünmüş yerleşimlerde bunlara ağ bağlantısını taklit
eden `link` eklenir. Tasarımda üç ilke izledik:

1. **Durumsuzluk tercih edilir.** `perception`, `planner` ve `controller` durum tutmaz; yeniden başladıklarında
   gelen ilk mesajla çalışmaya devam ederler. Durum tutmak zorunda olan iki düğüm (`localization`: poz,
   `mission`: ilerleme) durumlarını periyodik olarak diske yazar.
2. **Kontrolcü saf, bekçi şüphecidir.** Kontrolcü veri bayat olsa da elindeki son bilgiyle komut üretir; bayat
   veriye karşı koruma ayrı süreçteki guard'ın işidir. Böylece güvenlik mantığı tek yerde toplanır, ayrı test
   edilir (`tests/test_algorithms.py`) ve kontrolcüyle birlikte çökmez.
3. **Güvenlik kanalı bağımsızdır.** Guard, ham lidar verisini algılama–haritalama–planlama zincirinden bağımsız
   dinler. Zincirin tamamı çökse bile fren mesafesi denetimi sürer.

### 3.2 Veri kökeni damgalama

Her mesajın `header.stamp` alanı, mesajın *yayınlandığı* anı değil, içeriğinin **türediği ölçüm anını** taşır ve
zincir boyunca korunur: `/pose` damgası kullandığı odometri ölçümünün, `/cmd_vel_nav` damgası kullandığı
pozun damgasıdır. Sonuç: herhangi bir noktada `şimdi − stamp` doğrudan uçtan uca veri yaşıdır. Bu tek tasarım
kararı üç işi birden görür: (i) ölçüm altyapısı (ek izleme aracı gerekmez), (ii) guard'ın tazelik denetimi,
(iii) EKF'de gecikmiş ölçümlerin doğru ana uygulanması.

Alternatif — her düğümün mesajı kendi yayın anıyla damgalaması — yaygındır ama zincirdeki gecikmeyi **gizler**:
bayat bir pozdan türeyen komut "taze" görünür.

### 3.3 Güvenlik bekçisi (guard)

Guard, kontrolcü ile aktüatör arasına yerleşir ve kendi 20 Hz döngüsünde çalışır; girişleri kesilse bile
aktüatöre her çevrimde bir komut (gerekirse sıfır) gönderir. Açılışta `SAFE_STOP` durumundadır ve sağlıklı
olduğu kanıtlanmadan hareket izni vermez (*fail-safe default*).

Üç bağımsız hata dedektörü vardır (parametrelerle tek tek kapatılabilir, deneylerde karşılaştırılır):

| Dedektör | Ölçtüğü | Yakaladığı | Yakalayamadığı |
|---|---|---|---|
| Varış gözcüsü | Son mesajdan beri geçen süre (yerel monoton saat) | Çökme, kesinti, akışın durması | Düzenli gelen ama eski veri |
| Veri yaşı | `şimdi − stamp` | Sabit gecikme; zincirin herhangi bir halkasındaki takılma | Saat ileri kaymışsa bayat veri |
| DDS QoS olayları | Deadline ihlali, liveliness kaybı | Akışın durması (uygulama kodu olmadan) | Düzenli gelen ama eski veri |

Durum makinesi `NOMINAL → DEGRADED → SAFE_STOP` kademelerinden oluşur. Kötüleşme **anında**, iyileşme ise
koşullar 1 saniye kesintisiz temiz kaldıktan sonra ve **kademe kademe** gerçekleşir (histerezis); böylece
sınırdaki bir sinyal robotu dur–kalk salınımına sokmaz.

Yakınlık sınırlayıcı, robotun önündeki koridorda (yarı genişlik 0,36 m) en yakın lidar noktasına göre hızı fren
mesafesiyle sınırlar:

$$v \;\le\; \sqrt{2\,a_{\text{fren}}\,\bigl(d - d_{\text{marj}} - v\,t_{\text{tepki}}\bigr)}$$

($a_{\text{fren}} = 1$ m/s², $d_{\text{marj}} = 0{,}22$ m, $t_{\text{tepki}} = 0{,}15$ s.) Bu sınır durum değiştirmez,
yalnızca hızı keser.

### 3.4 Algoritmalar ve seçim gerekçeleri

| Bileşen | Seçilen yöntem | Gerekçe | Değerlendirilen alternatif |
|---|---|---|---|
| Konum kestirimi | EKF: odometri tahmini + reflektör menzil–kerteriz düzeltmesi [24]; **gecikmiş ölçüm** desteği | Düşük işlem yükü; kovaryans guard'a "konum ne kadar güvenilir" bilgisini verir; ölçüm gecikmesi açıkça modellenir | Parçacık filtresi (AMCL): çok kipli dağılımı temsil eder ama Python'da 25 Hz için pahalı; scan matching: işaret gerektirmez ama simetrik koridorlarda belirsiz |
| Haritalama | Log-odds doluluk ızgarası [24], [29]; kat planı ön bilgi olarak kilitli | Dinamik engeller serbest ışınlarla kendiliğinden silinir; planlayıcı için doğrudan kullanılabilir | Tam SLAM: konum zaten reflektörlerle çözüldüğü için gereksiz karmaşıklık |
| Planlama | 8-komşuluklu A* [25] + engele yakınlık maliyeti + görüş hattı kısaltma | En kısa yol garantisi; 120×70 hücrede Python ile ~5 ms; 1 Hz yeniden planlamaya uygun | Dijkstra (yönsüz, daha yavaş); RRT* (olasılıksal, ızgarada gereksiz); Hybrid-A* (diferansiyel sürüşte gerekmez) |
| Yol takibi | Regulated Pure Pursuit [26], [27] | Tek parametreli, kararlı; eğrilik/yakınlık/hedefe göre hız regülasyonu | DWA / MPC: daha iyi engel kaçınma ama işlem yükü ve ayar zorluğu yüksek; PID: eğri yollarda zayıf |
| Güvenlik | Kural tabanlı durum makinesi + fren mesafesi sınırı | Deterministik, tümüyle test edilebilir, açıklanabilir | Öğrenme tabanlı anomali tespiti: açıklanamaz, doğrulaması zor |

**Gecikmiş ölçümlü EKF.** Durum $x = [x, y, \theta]^\top$. Tahmin adımında odometri artımı $\delta$ durumla
bileştirilir ($x \leftarrow x \oplus \delta$). Reflektör ölçümü $z = [r, \varphi]^\top$ ve bilinen reflektör
konumu $(l_x, l_y)$ için ölçüm modeli:

$$h(x) = \begin{bmatrix} \sqrt{(l_x - x)^2 + (l_y - y)^2} \\ \operatorname{atan2}(l_y - y,\; l_x - x) - \theta \end{bmatrix}$$

Ölçüm $t_s$ anında alınmış ama $t_n > t_s$ anında ulaşmışsa, düğüm son 5 saniyenin odometri tamponundan
$t_s$ anındaki odometri pozunu enterpole eder, $t_s \to t_n$ arasındaki bağıl hareketi $\Delta$ hesaplar ve
düzeltmeyi geçmiş duruma uygular: $x_{t_s} = x_{t_n} \ominus \Delta$, düzelt, $x_{t_n} = x_{t_s}' \oplus \Delta$.
Tamponun dışında kalan ya da **gelecekten** damgalanmış ölçümler reddedilir. Süreç gürültüsü kat edilen yolla
doğrusal büyür; düzeltme gelmezse $\sigma$ dürüstçe artar ve guard bunu görür.

### 3.5 Yerleşim seçenekleri

| Kip | Yerleşim | Temsil ettiği gerçek senaryo |
|---|---|---|
| `central` | 9 düğüm tek süreçte, tek executor (tek ya da çok iş parçacıklı) | Bileşim (composition) ile tek süreçli gömülü dağıtım |
| `distributed` | Süreç başına bir düğüm, aynı makine | Standart ROS 2 `launch` dağıtımı |
| `split_edge` | Robot: `sim`, `localization`, `controller`, `guard`, `mission` · Edge: `perception`, `mapping`, `planner` | Ağır hesabın (algılama, haritalama, planlama) yakındaki sunucuya taşınması; **kontrol döngüsü robotta kapanır** |
| `split_cloud` | Robot: `sim`, `guard` · Edge: geri kalan her şey | İnce istemci robot; **kontrol döngüsü ağın üstünden kapanır** |

Bölünmüş kiplerde robot–edge konuları `link` düğümünden geçer. Model yön başına sırasıyla şunları uygular:
(1) hat kesikse düşür, (2) olasılıkla kayıp, (3) bant genişliği sınırı varsa tek sunuculu kuyruk — FIFO ya da
katı öncelikli, dolunca düşür, (4) yayılım gecikmesi + kırpılmış normal jitter, sıra korunarak teslim.

**Sınırlama:** bölünmüş kipler tek bir bilgisayarda çalışır; "edge" düğümleri ayrı süreçlerdir ama ayrı işlemci
değildir. Yani ağın etkisi modellenir, uzak bilgisayarın ek işlem gücü modellenmez.

### 3.6 Simülasyon ortamı ve gerekçesi

Robot, 24 × 14 m'lik bir fabrika/depo katında çalışır: dış duvarlar, altı raf bloğu, 30 reflektör direği,
kat planında **olmayan** iki palet (biri koridoru daraltır, diğeri bir koridoru tümüyle kapatır) ve orta
koridorda gidip gelen bir yük arabası. Simülatör (`simulation/r2g_sim`) bir ROS 2 düğümüdür: 100 Hz kinematik
entegrasyon, ivme sınırları, 360 ışınlı 8 m menzilli lidar (ızgara üzerinde vektörleştirilmiş ışın izleme),
ölçek hatası (%3) ve jiroskop sapması (0,006 rad/s) içeren tekerlek odometrisi, çarpışma tespiti.

Gazebo gibi bir fizik motoru yerine hafif bir kinematik simülatör yazmamızın nedenleri:

1. **Ölçümün geçerliliği.** Bu projede ölçülen büyüklük ROS 2 iletişim ve zamanlama davranışıdır. Fizik
   motoru ve grafik işleme işlemciyi/GPU'yu yoğun kullanır ve kendi zamanlama gürültüsünü ekler; hafif
   simülatörde ölçülen gecikme ve jitter otonomi yazılımına aittir.
2. **Tekrarlanabilirlik.** Gürültü üreteçleri sabit tohumludur; koşular arası fark zamanlamadan gelir.
3. **Taşınabilirlik.** Aynı kod Windows ve Linux'ta, GPU olmadan, yaklaşık 50 % tek çekirdek yüküyle çalışır;
   106 koşuluk deney paketi bir dizüstü bilgisayarda yaklaşık 1 saat 50 dakikada tamamlanır.

Bedeli: tekerlek kayması, dinamik, sensör gecikmesi gibi fiziksel etkiler modellenmez. Simülatör standart ROS 2
arayüzlerini (`LaserScan`, `Odometry`, `TwistStamped`) kullandığından, otonomi düğümleri değiştirilmeden Gazebo
ya da gerçek bir robotla çalıştırılabilir.

---

## 4. Deney düzeneği

### 4.1 Donanım ve yazılım

| | |
|---|---|
| Bilgisayar | HP Victus 16 dizüstü, 13. nesil Intel Core (hibrit mimari, 20 mantıksal çekirdek), 16 GB RAM |
| İşletim sistemi | Windows 11 Pro (10.0.26200) — gerçek zamanlı olmayan genel amaçlı çekirdek |
| ROS 2 | Jazzy Jalisco (RoboStack / conda-forge, `pixi` ile), Python 3.12, `rclpy` |
| DDS | eProsima Fast DDS (varsayılan; SHM + UDP), Eclipse Cyclone DDS |
| Zamanlayıcı | Windows zamanlayıcı çözünürlüğü `timeBeginPeriod(1)` ile 1 ms'ye indirildi; süreçler güç kısıtlamasından (`ProcessPowerThrottling`) çıkarıldı |

**Platformun ölçümlere etkisi dürüstçe belirtilmelidir:** Windows sert gerçek zaman güvencesi vermez; `rclpy`
yorumlanan bir dildir ve GIL nedeniyle süreç içinde paralel çalışamaz. Mutlak gecikme değerleri C++ (`rclcpp`)
ve `PREEMPT_RT` çekirdeğiyle daha küçük olur. Bu rapordaki sonuçlar mutlak değerlerden çok, **aynı platformda
yapılandırmalar arası farklar** olarak okunmalıdır.

### 4.2 Görev ve ölçütler

Deney paketinde kısa görev kullanılır: robot (2, 2) noktasından başlar ve üç yol noktasını ziyaret eder
(yaklaşık 33 m, hatasız koşuda ~35 s). Görev şu zorlukları içerir: palet nedeniyle daralan koridor, hareketli yük
arabasıyla kesişme, kapalı koridor nedeniyle yeniden planlama.

| Ölçüt | Tanım | Kaynak |
|---|---|---|
| Görev başarısı / süresi | Tüm yol noktalarına 100 s içinde ulaşıldı mı; ne kadar sürdü | `mission.csv` |
| Çarpışma sayısı | Robot gövdesinin bir engelle örtüştüğü ayrı olay sayısı | `sim.csv` |
| En küçük açıklık | Robot kenarı ile en yakın engel arasındaki en küçük mesafe | `sim.csv` |
| **Döngü veri yaşı** | Aktüatöre ulaşan komutun dayandığı ölçümün o andaki yaşı (ort., p95, maks) | `sim.csv` (`cmd_rx`) |
| **Kontrol jitter'ı** | Kontrolcü periyodunun 50 ms'den mutlak sapması (ort., p99, maks) | `controller.csv` (`tick`) |
| Konum hatası | EKF kestirimi ile gerçek poz arasındaki mesafe (RMS, maks) | `localization.csv` + `sim.csv` |
| Guard durum oranları | Görev süresinin NOMINAL / DEGRADED / SAFE_STOP içinde geçen yüzdesi | `guard.csv` |
| Tespit / durdurma süresi | Hata enjeksiyonu anından ilk DEGRADED / SAFE_STOP geçişine kadar | `events.csv` + `guard.csv` |
| Duruş mesafesi | Hata anından robot tam durana kadar kat edilen yol | `sim.csv` |
| Toparlanma süresi | Onarım (yeniden başlatma) anından NOMINAL'e dönüşe kadar | `guard.csv` |
| Kaynak kullanımı | Süreçlerin toplam CPU'su (tek çekirdek yüzdesi) ve RSS belleği | `resources.csv` |
| Throughput / kayıp | QoS mikro-kıyaslamada alınan veri hacmi ve kaybolan örnek oranı | `results/qos_bench/` |

### 4.3 Hata enjeksiyonu

| Hata türü | Nasıl enjekte edilir |
|---|---|
| Düğüm çökmesi | Süreç `TerminateProcess` / `SIGKILL` ile aniden öldürülür; belirli süre sonra yeniden başlatılır |
| Düğüm takılması | Süreç askıya alınır (suspend), sonra sürdürülür — süreç yaşıyor ama yanıt vermiyor |
| İşlem yükü | Düğümün geri çağrımına CPU yakan yapay gecikme (`proc_delay_ms`) |
| İşlemci çekişmesi | Aynı çekirdeklere sabitlenmiş CPU yakan arka plan süreçleri |
| Ağ gecikmesi / jitter / kayıp / bant sınırı / kesinti | `link` düğümünün parametreleri çalışma anında değiştirilir |
| Sensör kesintisi | Simülatörde lidar yayını susturulur |
| Saat kayması | Lidar zaman damgalarına sabit kayma eklenir |

Tüm enjeksiyonlar görev başlangıcına göre saniye cinsinden zamanlanır ve `events.csv`'ye kaydedilir.

### 4.4 Deney planı

| Deney | Soru | Koşu |
|---|---|---|
| E1 | Yerleşim seçimi gecikme, jitter ve kaynak kullanımını nasıl etkiler? | 5 yerleşim × 3 tekrar |
| E2 | Ağır bir geri çağrım kontrol döngüsünü tek süreçte ve çok süreçte nasıl etkiler? | 8 yapılandırma × 2 tekrar |
| E3 | Yavaş abonede güvenilirlik ve kuyruk derinliği gerçekte ne yapar? | 6 QoS birleşimi |
| E4 | Ağ gecikmesine dayanıklılık kontrol döngüsünün nerede kapandığına nasıl bağlıdır? Deadline QoS gecikmeyi görür mü? | 12 koşu |
| E5 | Paket kaybı ve bağlantı kesintisinde ne olur? | 8 koşu |
| E6 | Bant genişliği yetmediğinde kuyruk boyu ve önceliklendirme neyi değiştirir? | 4 koşu |
| E7 | Bir düğüm çökünce ne kadar sürede fark edilir, robot ne kadar yol gider, sistem nasıl toparlanır? | 12 koşu |
| E8 | Sensör kesintisi ve saat kayması füzyonu ve tazelik denetimini nasıl etkiler? | 6 koşu |
| E9 | DDS uygulaması ve taşıma katmanı fark yaratır mı? | 3 yapılandırma × 3 tekrar |
| E10 | İşlemci çekişmesi altında süreç önceliği işe yarar mı? | 3 yapılandırma × 2 tekrar |
| E11 | Görev, düğümler birbirini tam keşfetmeden başlarsa ne olur? | 4 yapılandırma × 3 tekrar |
| QoS | Mesaj boyutu ve abone hızına göre gecikme, kayıp, throughput | 14 yapılandırma × 2 DDS |

Toplam 106 görev koşusu (yaklaşık 109 dakika) ve 28 mikro-kıyaslama koşusu yapıldı. E1, E9 ve E11 üçer, E2 ve E10
ikişer tekrarlıdır; **E3–E8 tek tekrarlıdır**, bu deneylerdeki sayılar bir dağılım değil tek bir gözlemdir ve öyle
okunmalıdır. Tablolarda `a ± b` biçimi tekrarlar arası ortalama ± standart sapmadır.

Zamanlama ölçümlerinin açılış etkilerinden arınması için görev, bütün düğümlerin kalp atışı görüldükten 4 s sonra
başlatılır (E11'in "hemen başla" koşulları hariç). Açılışta yanıt vermeyen süreçler yeniden başlatılır; 106 koşunun
6'sında bir süreç bu şekilde yeniden başlatıldı (bkz. §5.12).

---

## 5. Bulgular

### 5.1 E1 — Yerleşim karşılaştırması (hatasız)

![E1](../results/figures/E1_deployment.png)

| Yerleşim | Başarı | Döngü veri yaşı ort. [ms] | Kontrol jitter p99 [ms] | CPU [% çekirdek] | Bellek [MB] | Süreç |
|---|---|---|---|---|---|---|
| Merkezi, tek iş parçacıklı executor | 3/3 | 32,0 ± 1,2 | 9,15 ± 2,79 | 52,9 | 117 | 1 |
| Merkezi, çok iş parçacıklı executor | 2/3 | 130,6 ± 66,8 | 98,4 ± 35,3 | 98,3 | 119 | 1 |
| Dağıtık (düğüm başına süreç) | 3/3 | 45,7 ± 9,0 | 1,84 ± 0,08 | 54,0 | 676 | 9 |
| Robot + edge (20 ms hat) | 3/3 | 51,0 ± 19,1 | 1,79 ± 0,07 | 60,3 | 749 | 10 |
| Robot + bulut (20 ms hat) | 3/3 | 106,3 ± 7,9 | 1,79 ± 0,09 | 48,1 | 749 | 10 |

Gözlemler:

- **Gecikme (ortalama) merkezi yerleşimde en düşük, jitter dağıtık yerleşimde en düşük.** Tek süreçte mesajlar
  süreç içinde kalır ve zamanlayıcılar aynı executor'da sabit sırayla çalışır: döngü veri yaşı 32 ms ve koşudan
  koşuya neredeyse sabittir (±1,2 ms). Buna karşılık kontrol periyodu, aynı iş parçacığını paylaşan diğer geri
  çağrımlar (harita güncelleme, planlama) tarafından geciktirilir: p99 sapma 9 ms, dağıtık yerleşimin beş katı.
- **Dağıtık yerleşimde döngü yaşının ortalaması koşudan koşuya 25–72 ms arasında değişir**, koşu içindeki
  yayılımı ise dardır (p95 − medyan ≈ 16 ms). Otuz hatasız dağıtık koşunun tümünde görülen bu örüntünün nedeni,
  kontrolcünün ve guard'ın ayrı süreçlerdeki 20 Hz'lik zamanlayıcılarının birbirine göre fazının açılışta rastgele
  belirlenmesidir: guard komutu aldıktan 0–50 ms sonra iletir ve bu ek bütün koşu boyunca sabit kalır. Yani
  dağıtık sistemde **eşzamanlanmamış periyodik düğümler arasındaki faz**, ortalama gecikmenin iletişim
  maliyetinden daha büyük bir bileşenidir. Bu yüzden 40 ms'den küçük ortalama farklarını (örneğin dağıtık ile
  robot+edge arasındaki farkı) anlamlı saymıyoruz.
- **Çok iş parçacıklı executor bu platformda zararlıdır.** `rclpy`'de iş parçacıkları GIL'i paylaştığından
  paralellik kazanılmaz; kilit çekişmesi işlemciyi doyurur (CPU %98), komut hızı 20 Hz'den 17,8 Hz'e düşer,
  kontrol jitter'ı p99 98 ms olur ve üç koşudan biri görevi 100 s içinde bitiremez. Kuramsal olarak "geri çağrımları
  paralel çalıştırarak gecikmeyi azaltan" seçenek, pratikte en kötü yapılandırmadır (bkz. §6.4).
- **Kaynak bedeli bellektedir.** Dokuz ayrı Python süreci 676 MB, tek süreç 117 MB kullanır (5,8 kat). CPU
  tüketimi ise benzerdir (53–54 %); DDS üzerinden süreçler arası iletişim bu mesaj boyutlarında ölçülebilir bir CPU
  farkı yaratmamıştır.
- **Kontrol döngüsünü ağ üzerinden kapatmak** (robot+bulut), döngü yaşına hat gecikmesinin iki katını ekler:
  odometri yukarı, komut aşağı gider. Aynı yerleşim gecikmesiz hatta 63 ms (E4), 20 ms'lik hatta 106 ms ölçüldü.
  Robot+edge yerleşiminde kontrol döngüsü hattan geçmediği için bu artış görülmez.

### 5.2 E2 — İşlem yükü: tek süreç ve çok süreç

![E2](../results/figures/E2_compute_load.png)

Algılama düğümünün tarama geri çağrımına işlemci yakan yapay bir gecikme eklendi (ağır bir algılama modelini
taklit eder).

| Yapılandırma | Başarı | Görev süresi [s] | Kontrol jitter p99 [ms] | Döngü yaşı p95 [ms] | İşlenen tarama [Hz] |
|---|---|---|---|---|---|
| Tek süreç (tek iş parç.), yük 0 | 2/2 | 34,1 | 7,3 | 50 | 10,0 |
| Tek süreç (tek iş parç.), yük 60 ms | 2/2 | 42,2 | 58,8 | 209 | 10,0 |
| Tek süreç (tek iş parç.), yük 120 ms | 0/2 | – | 148,0 | 592 | 7,8 |
| Tek süreç (çok iş parç.), yük 60 ms | 0/2 | – | 142,5 | 739 | 6,4 |
| Tek süreç (çok iş parç.), yük 120 ms | 0/2 | – | 134,3 | – | 5,0 |
| Dağıtık, yük 0 | 2/2 | 34,4 | 1,74 | 75 | 10,0 |
| Dağıtık, yük 60 ms | 2/2 | 34,4 | 1,86 | 76 | 10,0 |
| Dağıtık, yük 120 ms | 2/2 | 34,5 | 1,79 | 73 | 8,3 |

Tek süreçte 60 ms'lik geri çağrım kontrol periyodunu (50 ms) doğrudan bloke eder: jitter p99 7 → 59 ms, döngü
yaşı 50 → 209 ms, görev %24 uzar. 120 ms'lik yükte geri çağrım periyodu aşar (kullanım oranı > 1), guard sürekli
DEGRADED kalır ve görev tamamlanamaz. Dağıtık yerleşimde aynı yük kontrol döngüsüne **hiç yansımaz** (jitter p99
1,8 ms, görev süresi değişmez); yalnızca yüklenen düğümün kendi çıktısı yaşlanır (algılama çıkış yaşı 1 → 171 ms)
ve 120 ms'de tarama hızı 8,3 Hz'e düşer. Bu, süreç yalıtımının sağladığı **zamansal hata sınırlamasıdır**
(fault containment): bir düğümün zaman bütçesini aşması diğerlerinin zamanlamasını bozmaz.

Çok iş parçacıklı executor burada da beklenenin tersini yapar: 60 ms'lik yükte tek iş parçacıklı executor görevi
tamamlarken çok iş parçacıklı executor tamamlayamaz (%93 SAFE_STOP). İşlemci yakan bir Python iş parçacığının
GIL'i diğer geri çağrımlardan esirgemesi olası nedendir; ayrıca doğrulamadık.

### 5.3 E3 ve QoS mikro-kıyaslaması — Güvenilirlik ve kuyruk derinliği

![E3](../results/figures/E3_qos_queue.png)

Algılama düğümü bir taramayı 130 ms'de işleyecek biçimde yavaşlatıldı (lidar 100 ms'de bir yayınlar; abone
yayıncıdan yavaştır). Tarama aboneliğinin QoS'u değiştirildi:

| QoS | İşlenen taramanın yaşı ort. [ms] | Reflektör gözlem yaşı [ms] | Konum hatası RMS [m] | En küçük açıklık [m] |
|---|---|---|---|---|
| BEST_EFFORT, KEEP_LAST 1 | 49 | 180 | 0,025 | 0,27 |
| BEST_EFFORT, KEEP_LAST 5 | 451 | 581 | 0,026 | 0,33 |
| BEST_EFFORT, KEEP_LAST 20 | 1943 | 2072 | 0,058 | 0,22 |
| RELIABLE, KEEP_LAST 1 | 50 | 181 | 0,019 | 0,32 |
| RELIABLE, KEEP_LAST 5 | 451 | 581 | 0,028 | 0,32 |
| RELIABLE, KEEP_LAST 20 | 1945 | 2075 | 0,058 | 0,12 |

İki sonuç açıktır. Birincisi, **veri yaşını belirleyen güvenilirlik değil kuyruk derinliğidir**: derinlik 1 → 5 →
20 için yaş 49 → 451 → 1943 ms olur ve RELIABLE ile BEST_EFFORT arasında fark yoktur (≤ 2 ms). Yavaş abonede kuyruk
her zaman doludur; abone kuyruğun en eski öğesini işler, dolayısıyla yaş ≈ derinlik × yayın periyodu olur.
İkincisi, **işlenen tarama hızı bütün yapılandırmalarda aynıdır** (7,6 Hz): büyük kuyruk ya da RELIABLE daha fazla
veri işletmez, yalnızca daha eski veri işletir. Görev altı koşuda da tamamlandı; ancak derinlik 20'de konum hatası
iki katına çıktı ve engellere en yakın geçiş mesafesi 0,12 m'ye kadar düştü (tek koşu).

Aynı etki, ayrı süreçlerde bir yayıncı ve bir aboneden oluşan mikro-kıyaslamada yalıtılmış olarak ölçüldü
(`results/qos_bench/`):

![QoS](../results/figures/QoS_bench.png)

| Yayın 100 Hz, abone 30 ms/mesaj | Kayıp [%] | İşlenen verinin yaşı ort. [ms] |
|---|---|---|
| KEEP_LAST 1 (BEST_EFFORT / RELIABLE) | 67,3 / 67,3 | 5,0 / 5,0 |
| KEEP_LAST 10 (BEST_EFFORT / RELIABLE) | 65,0 / 65,0 | 101 / 101 |
| KEEP_LAST 100 (BEST_EFFORT / RELIABLE) | 42,5 / 42,5 | 1344 / 1347 |

`RELIABLE` + `KEEP_LAST N` birleşiminde kayıp oranı `BEST_EFFORT` ile **virgülüne kadar aynıdır**; iki DDS
uygulamasında da sonuç değişmez. RELIABLE yalnızca hat üzerindeki kaybı onarır; abonenin kuyruğu dolduğunda eski
örneklerin üzerine yazılması "kayıp" sayılmaz ve onarılmaz. (Derinlik 100'deki daha düşük kayıp, 4 saniyelik
deneyde kuyruğun henüz dolmamış olmasından kaynaklanır; kararlı durumda oran yine ≈ %67'dir.)

Mesaj boyutu taramasında (50 Hz, aynı makine):

| Boyut | Fast DDS BEST_EFFORT | Fast DDS RELIABLE | Cyclone DDS BEST_EFFORT | Cyclone DDS RELIABLE |
|---|---|---|---|---|
| 1 kB — medyan gecikme [ms] | 0,46 | 0,42 | 0,42 | 0,44 |
| 64 kB | 0,48 | 0,51 | 0,54 | 0,53 |
| 512 kB | 1,15 | 0,80 | 1,20 | 1,22 |
| 2 MB | 2,58 (**%15 kayıp**) | 2,83 (p99 26,8) | 3,27 | 3,38 |
| 2 MB — throughput [Mbit/s] | 683 | 800 | 800 | 800 |

64 kB'a kadar gecikme boyuttan neredeyse bağımsızdır (≈ 0,5 ms); sonrasında kopyalama ve parçalama maliyeti
baskın olur. Fast DDS'te 2 MB'lık BEST_EFFORT mesajların %15'i **aynı makinede bile** kaybolmuş, RELIABLE bu kaybı
kapatmış fakat kuyruk gecikmesini büyütmüştür (p99 3,9 → 26,8 ms). Cyclone DDS'te bu boyutta kayıp görülmedi.

### 5.4 E4 — Ağ gecikmesi: kontrol döngüsü nerede kapanmalı?

![E4](../results/figures/E4_link_delay.png)

| Tek yön gecikme | Robot+edge: süre [s] / NOMINAL | Robot+bulut: süre [s] / durum | Bulut, döngü yaşı [ms] | DDS deadline olayı |
|---|---|---|---|---|
| 0 ms | 34,3 / %100 | 34,3 / %100 NOMINAL | 63 | 0 |
| 50 ms | – | 35,0 / %100 NOMINAL | 169 | 0 |
| 100 ms | 35,0 / %100 | 36,0 / %3 DEGRADED | 252 | 0 |
| 200 ms | 35,3 / %100 | **92,9 / %100 DEGRADED** | 454 | 0 |
| 400 ms | 37,0 / %100 | **başarısız / %100 SAFE_STOP** | – | 0 |

- **Robot+edge yerleşimi 400 ms'lik hat gecikmesine kadar görevi tamamladı** (süre 34,3 → 37,0 s, guard hep
  NOMINAL). Bu yerleşimde hattan yalnızca yavaş değişen veriler (plan, reflektör gözlemleri) geçer; gecikmiş
  gözlemler EKF'te ölçüm anındaki konuma göre işlendiğinden konum hatası da anlamlı biçimde büyümez (0,023 → 0,029 m).
- **Robot+bulut yerleşiminde gecikme doğrudan kontrol döngüsüne girer.** 200 ms'de döngü yaşı 454 ms olur, guard
  bütün görev boyunca DEGRADED kalır (hız 0,35 m/s ile sınırlı) ve görev 2,7 kat uzar; 400 ms'de döngü yaşı durdurma
  eşiğini (700 ms) aşar ve robot hiç hareket etmez. Bu **güvenli ama kullanışsız** bir sonuçtur.
- **Veri yaşı denetimi kapatıldığında** (`*_noage` koşuları) guard gecikmeyi göremez: 200 ms'de görev 45 s'de
  biter (yani 439 ms eski veriyle tam hızda sürülmüştür), 400 ms'de robot 838 ms eski veriyle sürer, yolu izleyemez
  ve görevi tamamlayamaz; guard bu sırada %100 NOMINAL bildirir. Bu koşuda çarpışma olmaması yakınlık
  sınırlayıcısının (ham lidarla robot üzerinde çalışır) işidir.
- **DDS Deadline QoS'u on iki koşunun hiçbirinde tetiklenmedi** (0 olay). Sabit gecikme mesajların *aralığını*
  değiştirmez; Deadline yalnızca aralığa bakar. Bu, §6.4'teki "teorik vaat – pratik etki" karşılaştırmasının ana
  örneğidir.

### 5.5 E5 — Paket kaybı ve bağlantı kesintisi

![E5](../results/figures/E5_link_loss.png)

| Koşul | Robot+edge | Robot+bulut |
|---|---|---|
| %10 kayıp | 34,7 s, %100 NOMINAL | 38,4 s, %13,5 DEGRADED, 4 deadline olayı |
| %30 kayıp | 34,7 s, %100 NOMINAL | 64,4 s, %74,5 DEGRADED, 49 deadline olayı |
| %60 kayıp | 35,5 s, %100 NOMINAL | **başarısız** (2/3), %88 DEGRADED + %12 SAFE_STOP, 303 deadline olayı |
| 5 s kesinti | 35,9 s, %6,7 DEGRADED | 41,3 s, %13,7 SAFE_STOP |

Robot+edge yerleşimi %60 kayıpta bile etkilenmez: kontrol döngüsü hattan geçmez, reflektör gözlemlerinin
yarısından fazlası kaybolsa da kalanlar konumu tutmaya yeter. 5 saniyelik kesintide robot **son geçerli planı
izlemeyi sürdürür**; guard yalnızca konum belirsizliği büyüdüğü için kısa süre DEGRADED'e geçer (`pose_uncertain`).
Robot+bulut yerleşiminde her kayıp bir komut boşluğudur: kayıp arttıkça DEGRADED süresi artar ve %60'ta görev
tamamlanamaz. Kesintide robot durur (SAFE_STOP), bağlantı dönünce 1 s'lik histerezisten sonra kaldığı yerden devam
eder. Gecikmenin aksine, **kaybı DDS Deadline olayı da görür** (boşluklar aralığı büyütür).

### 5.6 E6 — Bant genişliği paylaşımı

![E6](../results/figures/E6_bandwidth.png)

Robot+bulut yerleşiminde yukarı yön (lidar + odometri, toplam ≈ 525 kbit/s) 300 kbit/s ile sınırlandı:

| Kuyruk | Başarı | Yukarı yön gecikmesi [ms] | Döngü yaşı ort. [ms] | NOMINAL [%] | Konum hatası RMS [m] |
|---|---|---|---|---|---|
| Sınırsız hat | 1/1 | 10 | 73 | 100 | 0,022 |
| FIFO, 64 kB kuyruk | **0/1** | **1694** | – | 0 (%100 SAFE_STOP) | 0,024 |
| FIFO, 6 kB kuyruk | 1/1 | 153 | 221 | 73 | 0,038 |
| Öncelikli (odometri > lidar), 6 kB | 1/1 | 91 | 141 | 100 | 0,072 |

Büyük kuyruk "veri kaybetmemek" için seçilir; sonuç bunun tersidir: 64 kB'lık kuyruk dolu kalır ve her paket
1,7 s bekler (bufferbloat [21]), robot hiç hareket edemez. Kuyruğu 6 kB'a küçültmek daha çok paket düşürür ama
gecikmeyi 153 ms'ye indirir ve görev tamamlanır. Kontrol döngüsünün ihtiyacı olan odometriye öncelik vermek
döngü yaşını 141 ms'ye indirir ve guard'ı sürekli NOMINAL tutar; bedelini lidar öder (konum hatası
0,038 → 0,072 m, görev 3 s uzar). Yani darboğazda doğru soru "ne kadar tampon" değil, **"hangi akış
bekleyebilir"** sorusudur.

### 5.7 E7 — Düğüm çökmesi ve yeniden başlatma

![E7](../results/figures/E7_node_crash.png)

Hatalar görevin 20. saniyesinde (algılama için 12. saniyede), robot hareket hâlindeyken enjekte edildi; öldürülen
süreçler 5–15 s sonra yeniden başlatıldı, dondurulanlar 3 s sonra sürdürüldü.

| Hata | Çarpışma | İlk tespit [ms] | Tespit eden | SAFE_STOP [ms] | Duruş mesafesi [m] | Toparlanma [ms] | Görev |
|---|---|---|---|---|---|---|---|
| Kontrolcü çöktü | 0 | 157 | DDS liveliness/deadline olayı | 457 | 0,43 | 3214 | 41,8 s |
| Kontrolcü çöktü, **guard yok** | **6** | – | – | – | 4,73 | – | 42,2 s |
| Kontrolcü dondu (suspend) | 0 | 134 | DDS olayı | 433 | 0,43 | 2081 | 38,7 s |
| Lokalizasyon çöktü | 0 | 300 | komut veri yaşı | 701 | 0,62 | 4201 | 42,7 s |
| Lokalizasyon çöktü, **guard yok** | 0 | – | – | – | (3 s'de 2,97 m) | – | 41,4 s |
| Lokalizasyon dondu | 0 | 306 | komut veri yaşı | 707 | 0,59 | 2107 | 38,7 s |
| Algılama çöktü | 0 | 3727 | konum belirsizliği | – | – | 4295 | 44,9 s |
| Haritalama çöktü | 0 | – | (tepki gerekmez) | – | – | – | 34,1 s |
| Planlayıcı çöktü | 0 | – | (tepki gerekmez) | – | – | – | 43,1 s |
| Görev yürütücüsü çöktü | 0 | – | (tepki gerekmez) | – | – | – | 43,8 s |
| Guard çöktü, sürücü gözcüsü yok | **1** | – | – | – | 4,52 | – | 43,7 s |
| Guard çöktü, sürücü gözcüsü var | 0 | – | sürücü zaman aşımı | – | 0,56 | – | 41,5 s |

- **Koruma olmadan kontrolcünün çökmesi 6 çarpışmayla sonuçlandı**: robot son aldığı hız komutuyla 4,7 m sürdü.
  Guard ile aynı hata 157 ms'de fark edildi, robot 0,43 m'de durdu, süreç yeniden başlatıldıktan 3,2 s sonra görev
  kaldığı yerden sürdü ve tamamlandı.
- **Üç dedektör farklı hataları yakalar.** Kontrolcünün ölümünü en hızlı DDS olayları yakalar (134–157 ms;
  deadline 150 ms). Lokalizasyon öldüğünde kontrolcü **yaşamaya ve 20 Hz'de komut yayınlamaya devam eder**: varış
  gözcüsü ve Deadline QoS hiçbir şey görmez; hatayı yalnızca veri kökeni damgasına dayanan yaş denetimi yakalar
  (300 ms). Guard'sız koşuda döngü veri yaşı 6,2 s'ye çıkmış, robot 3 s içinde 2,97 m "kör" sürmüştür; bu koşuda
  çarpışma olmaması (en küçük açıklık 0,13 m) güvence değil rastlantıdır.
- **Donma (suspend) ile çökme aynı sürede tespit edilir**, çünkü dedektörler süreç varlığına değil veri akışına
  bakar. Bu, işletim sistemi düzeyindeki "süreç yaşıyor mu" denetiminin (launch `respawn`) göremediği hata türüdür.
- **Kademeli bozulma:** algılama ölünce robot durmaz; konum belirsizliği eşiği aşılınca (3,7 s) yavaşlar
  (%31 DEGRADED) ve görevi tamamlar. Haritalama ölünce görev hiç etkilenmez (son harita kullanılır). Planlayıcı
  ölünce robot son planın sonuna kadar gider ve bekler; planlayıcı dönünce devam eder (+9 s). Görev yürütücüsü
  ölünce ilerleme diskteki kayıttan (checkpoint) geri yüklenir ve görev baştan başlamaz.
- **Guard tek hata noktasıdır.** Guard ölürse ve motor sürücüsünde komut zaman aşımı yoksa robot son komutla
  4,5 m gider ve çarpar. Sürücü tarafındaki 300 ms'lik basit gözcü (`cmd_timeout_ms`) aynı durumda robotu 0,56 m'de
  durdurur. Güvenlik işlevi tek bir yazılım bileşenine bırakılmamalıdır.
- **Toparlanma süresinin büyük kısmı süreç açılışıdır**: donmadan dönüş 2,1 s (1 s histerezis dahil), yeniden
  başlatmadan dönüş 3,2–4,3 s sürer (Python yorumlayıcısı + DDS keşfi).

### 5.8 E8 — Sensör kesintisi ve saat kayması

![E8](../results/figures/E8_clock_skew.png)

| Koşul | Başarı | Konum hatası RMS [m] | Haritada kullanılan / atlanan tarama | Guard |
|---|---|---|---|---|
| Lidar 4 s sustu | 1/1 (39,4 s) | 0,021 | 354 / 0 | 293 ms'de tespit, 393 ms'de SAFE_STOP, 2,0 s'de toparlanma |
| Kayma yok | 1/1 | 0,025 | 343 / 0 | %100 NOMINAL |
| Lidar saati 100 ms geride | 1/1 | 0,101 | 340 / 0 | %100 NOMINAL |
| Lidar saati 250 ms geride | 1/1 | 0,237 | 345 / 0 | %3 DEGRADED |
| Lidar saati 100 ms ileride | **0/1** | 0,374 | 15 / 985 | %97 DEGRADED |
| Lidar saati 250 ms ileride | **0/1** | 0,224 | 0 / 1000 | %97 DEGRADED |

Saat kaymasının yönü sonucu belirler:

- **Damga geride** (ölçüm olduğundan eski görünür): füzyon çalışmaya devam eder ama gözlem yanlış andaki konuma
  uygulanır; konum hatası kaymayla yaklaşık doğrusal büyür (0,025 → 0,10 → 0,24 m; 1 m/s hızda 100 ms ≈ 0,1 m).
  Hiçbir bileşen hata bildirmez — sessiz bir bozulmadır.
- **Damga ileride** (ölçüm "gelecekten" gelir): haritalama düğümü tarama anına karşılık gelen konumu bulamaz ve
  taramaların neredeyse tümünü atlar (985/1000). Kat planında olmayan palet haritaya hiç işlenmez, planlayıcı
  paletin içinden geçen yolu üretmeye devam eder, robot paletin önünde durur ve görev tamamlanamaz. Çarpışma olmaz:
  ham lidar mesafesiyle çalışan yakınlık sınırlayıcısı zaman damgasına bağlı değildir.

Bu deney, zaman senkronizasyonunun dağıtık algılamada bir "iyileştirme" değil **ön koşul** olduğunu ve zamana
bağlı olmayan bir son savunma hattının değerini gösterir. Tek koşuya dayanır; eşik (100 ms ile 120 ms'lik eşleme
toleransı arasındaki ilişki) ayrıca taranmamıştır.

### 5.9 E9 — DDS uygulaması ve taşıma katmanı

![E9](../results/figures/E9_dds_vendor.png)

| | Döngü yaşı ort. [ms] | Kontrol jitter p99 [ms] | CPU [% çekirdek] | Bellek [MB] |
|---|---|---|---|---|
| Fast DDS (paylaşımlı bellek) | 51,8 ± 22,5 | 1,76 | 53,2 ± 4,0 | 678,5 |
| Fast DDS (yalnızca UDP) | 56,9 ± 10,9 | 1,82 | 54,0 ± 4,6 | 654,7 |
| Cyclone DDS | 50,4 ± 19,4 | 1,78 | 60,4 ± 3,5 | 578,7 |

Bu iş yükünde (en büyük mesaj ≈ 6 kB'lık lidar taraması) üç yapılandırma arasında **zamanlama açısından ölçülebilir
bir fark yoktur**; döngü yaşındaki farklar §5.1'deki faz etkisinin içinde kalır. Fark kaynak kullanımındadır:
Cyclone DDS %15 daha az bellek, yaklaşık %13 daha fazla CPU kullandı. Paylaşımlı bellek taşımasının yararı büyük
mesajlarda bile sınırlı kaldı (§5.3: 512 kB'ta Fast DDS 0,80–1,15 ms, Cyclone 1,20–1,22 ms); küçük mesajlı bir
kontrol sisteminde "SHM daha hızlıdır" beklentisinin karşılığı ölçülmedi, buna karşılık SHM'nin işletim maliyeti
vardır (§5.12).

### 5.10 E10 — İşlemci çekişmesi ve süreç önceliği

![E10](../results/figures/E10_cpu_contention.png)

Otonomi süreçleri iki çekirdeğe sabitlendi; 3. saniyede aynı çekirdeklerde işlemci yakan altı arka plan süreci
başlatıldı.

| Koşul | Başarı | Kontrol jitter p99 [ms] | Döngü yaşı maks [ms] | DEGRADED / SAFE_STOP [%] |
|---|---|---|---|---|
| İki çekirdek, yük yok | 2/2 | 1,94 | 76 | 0 / 0 |
| İki çekirdek + arka plan yükü | **0/2** | 475 | 679 | 52 / 43 |
| Aynı, guard + kontrolcü + lokalizasyon yüksek öncelikli | 2/2 | 1,81 | 159 | 1,8 / 0 |

Dokuz süreç iki çekirdekte sorunsuz çalışır; süreç yalıtımı tek başına işlemci çekişmesine karşı korumaz: arka plan
yükü altında kontrol periyodu yarım saniyeye kadar sapar ve görev tamamlanamaz (guard robotu durdurduğu için
çarpışma olmaz). Yalnızca **üç kritik sürecin önceliğini yükseltmek** zamanlamayı yüksüz duruma döndürür (p99
1,81 ms). Bu, sabit öncelikli zamanlamanın [10] temel sonucunun pratikteki karşılığıdır ve dağıtık yerleşimin
merkeziye göre bir üstünlüğünü gösterir: öncelik süreç bazında verilebildiği için kritik zincir, kritik olmayan
işlerden (haritalama, planlama, izleme) ayrılabilir. Tek süreçte bütün geri çağrımlar aynı önceliği paylaşır.

### 5.11 E11 — Açılışta keşif gecikmesi

![E11](../results/figures/E11_startup_discovery.png)

Görev yürütücüsü ilk hedefi, düğümler açıldıktan hemen sonra (konum geldikten 2,5 s sonra) yayınladığında,
planlayıcının bu hedefe ilk planı üretme süresi:

| Yapılandırma | Hedef → ilk plan [ms] | Görev süresi [s] |
|---|---|---|
| Fast DDS (SHM), hemen başla | 485 ± 135 | 34,9 |
| Fast DDS (UDP), hemen başla | 244 ± 47 | 34,8 |
| Cyclone DDS, hemen başla | 6,5 ± 0,8 | 34,5 |
| Fast DDS (SHM), hazır olunca başla | 5,1 ± 0,1 | 34,5 |

Fast DDS'te geç açılan planlayıcının (SciPy içe aktarımı nedeniyle en yavaş açılan süreç) diğer düğümlerle
eşleşmesi görev başladığında henüz tamamlanmamıştır; ilk plan yarım saniyeye yakın gecikir ve robot bu sürede
bekler. Cyclone DDS'te eşleşme görev başlamadan bitmiştir. Görevi "bütün düğümler görüldü + 4 s" koşuluyla
başlatmak gecikmeyi tümüyle ortadan kaldırır. Etki küçüktür (görev süresinde ≈ 0,4 s) ama öğreticidir: `ros2 node
list` çıktısında görünen bir düğüm henüz **bütün konularında eşleşmiş** olmayabilir; "hazır" olmak süreç düzeyinde
değil uç nokta (endpoint) düzeyinde tanımlanmalıdır.

Geliştirme sırasında bu anda bütün süreçleri etkileyen ≈ 300 ms'lik bir takılma da gözlemiştik; **son deney
paketinde bu takılma yeniden üretilemedi** (ilk 3 saniyedeki en uzun kontrol periyodu sapması dört yapılandırmada da
≤ 2 ms). Önceki gözlem, §5.12'de anlatılan paylaşımlı bellek artıklarının ve zamanlayıcı kısıtlamasının giderilmediği
koşullara aitti; hangisinden kaynaklandığını ayırmadık.

### 5.12 Geliştirme sırasında karşılaşılan sorunlar ve başarısız denemeler

Aşağıdakiler planlanmış deneyler değil, sistemi çalıştırırken karşılaştığımız ve ölçümleri geçersiz kılan
sorunlardır. İlk iki tam deney paketi bu nedenlerle atıldı.

| Sorun | Belirti | Kök neden | Çözüm |
|---|---|---|---|
| Paylaşımlı bellek artıkları | Koşular ilerledikçe açılış yavaşladı; süreçlerde ≈ 350 ms'lik takılmalar | Süreçler `TerminateProcess` ile öldürülünce Fast DDS'in SHM dosyaları silinmiyor (490 dosya, 88 MB birikti) | Koşu başında artıkları sil; koşu sonunda düğümleri düzgün kapat |
| Açılışta kilitlenen süreç | Düğüm açılıyor ama hiç mesaj yayınlamıyor, günlük boş | Bilinmiyor (süreç DDS'e katılırken takılıyor gibi görünüyor); 106 koşuda, yaklaşık bin süreç açılışında 6 kez | Kalp atışı tabanlı açılış denetimi + yeniden başlatma |
| Zamanlayıcı çözünürlüğünün kaybı | Art arda koşuların bir bölümünde kontrol jitter'ı p99 1,8 → 13 ms | Windows 11, arka plandaki süreçlerin `timeBeginPeriod(1)` isteğini yok sayabiliyor (olası neden) | Süreç, güç kısıtlamasından `SetProcessInformation` ile çıkarılıyor; son pakette 13 ms rejimi hiç görülmedi |
| Tek seferlik hedefin kaybı | Kayıplı hatta robot hiç hareket etmedi, guard %100 NOMINAL | İlk bağlantı emülatörü RELIABLE akışları da düşürüyordu; bir kez yayınlanan `/goal` kayboldu | Emülatörde güvenilir akışlar yeniden gönderim gecikmesi alır; (gerçek sistemde: hedefin periyodik yinelenmesi) |
| Eski gözlemle konum sapması | Derin kuyruklu koşuda konum hatası 1,7 m | EKF süreç gürültüsü iyimserdi; eski gözlemler kapıda reddedildi ve hata büyüdü | Yola göre doğrusal süreç gürültüsü, uyarlanabilir kapı |
| Cyclone DDS yerel keşif | Düğümler birbirini görmedi | `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` bu kurulumda Cyclone ile çalışmıyor | Cyclone için `SUBNET` |
| `ros2` komutu açılmıyor | "failed to create process" | Ortam yolu boşluk içeriyor ("robot proje") | `scripts/launch.py` sarmalayıcısı (`pixi run launch`) |

Dördüncü satır özellikle öğreticidir: sistem "sağlıklı" görünürken görev ilerlemiyordu, çünkü guard yalnızca
**periyodik** akışları izler. Olay tabanlı, tek seferlik mesajların (hedef, kip değişimi) kaybı zamanlama tabanlı
hiçbir dedektörle görülemez; bunlar için uçtan uca onay ya da periyodik yineleme gerekir.

---

## 6. Tartışma

### 6.1 Merkezi ve dağıtık yerleşimin karşılaştırması

| Ölçüt | Merkezi (tek süreç) | Dağıtık (süreç başına düğüm) | Kontrol döngüsü ağ üstünden |
|---|---|---|---|
| **Latency** (döngü veri yaşı, ort.) | En düşük ve kararlı: 32 ± 1 ms | 46 ± 9 ms; koşudan koşuya 25–72 ms (zamanlayıcı fazı) | 106 ms (20 ms hat); hat gecikmesinin ≈ 2 katı + faz kadar artar |
| **Jitter** (kontrol periyodu, p99) | 9 ms; yük altında 59–148 ms | 1,8 ms; başka düğümün yükünden etkilenmez | 1,8 ms (periyot kararlı, veri eski) |
| **Throughput** | Süreç içi; komut 20 Hz. Çok iş parç. executor'da 17,8 Hz'e düşer | 20 Hz; aynı makinede 64 kB'a kadar ≈ 0,5 ms, 2 MB'ta 800 Mbit/s | Hat kapasitesiyle sınırlı; 525 kbit/s istek 300 kbit/s hatta kuyruk politikasına bağlı |
| **Reliability** (hata altında görev) | Tek geri çağrımın gecikmesi bütün sistemi geciktirir; süreç çökerse her şey gider | Düğüm tek başına çöker ve yeniden başlar; 12 çökme/donma senaryosunun tümünde görev tamamlandı, çarpışma yalnızca korumanın devre dışı olduğu 2 koşuda oldu | Hat kusurlarına doğrudan açık: 200 ms gecikme ya da %30 kayıpta görev 2–3 kat uzar |
| **Resource utilization** | 117 MB, %53 CPU | 676 MB (5,8 kat), %54 CPU | 749 MB, %48–60 CPU |

Tek cümleyle: **merkezi yerleşim ortalamayı, dağıtık yerleşim en kötü durumu iyileştirir.** Ortalama gecikme ve
bellek açısından tek süreç üstündür [8]; öngörülebilirlik (jitter), hata sınırlama, bağımsız yeniden başlatma ve
süreç bazında önceliklendirme açısından çok süreç üstündür. Hangi düğümlerin hangi makinede çalışacağı ise ayrı bir
karardır ve bu çalışmadaki en keskin sonucu verir: **kontrol döngüsünü kapatan zincir (odometri → konum → kontrol →
guard → sürücü) robotun üzerinde kalmalıdır**; hattan geçebilecek olanlar yavaş değişen ve gecikmeye dayanıklı
verilerdir (harita, plan, reflektör gözlemleri).

### 6.2 Güvenlik ile hesaplama başarımı arasındaki denge

Guard'ın her eşiği bir ödünleşimdir [20]:

- **Tespit hızı – yanlış alarm.** Komut varış eşiği 200 ms (dört periyot) seçildi. Hata enjekte edilmeyen 51 koşunun
  50'sinde guard %100 NOMINAL kaldı (tek istisna, görevin keşif tamamlanmadan başlatıldığı bir E11 koşusudur: %2
  DEGRADED); bedeli, kontrolcü çöktüğünde robotun durma kararına kadar ≈ 0,45 s daha
  sürmesidir (duruş 0,43 m). Eşiği yarıya indirmek duruş mesafesini kısaltır, ancak §5.10'daki gibi yüklü bir
  işlemcide sahte durmalara yol açar.
- **Güvenlik – kullanılabilirlik.** Robot+bulut yerleşiminde 200 ms gecikmede guard görevi 2,7 kat uzatır, 400 ms'de
  tümüyle engeller. Yaş denetimini kapatmak görevi hızlandırır (45 s) ama robotu yarım saniyelik veriyle tam hızda
  sürer. "Güvenli" sistem daha yavaştır; doğru çözüm eşiği gevşetmek değil, **mimariyi değiştirmektir** (döngüyü
  robota taşımak: aynı gecikmede 35 s, %100 NOMINAL).
- **Güvenlik – işlem bütçesi.** Guard'ın kendisi ucuzdur (20 Hz'de birkaç karşılaştırma) fakat komut yoluna bir
  düğüm ve bir zamanlayıcı fazı (ortalama ≈ 25 ms) ekler. Ağır algılama (120 ms/kare) görevi tek süreçte başarısız
  kılar; aynı algoritma ayrı süreçte bedelsizdir. Algılama kalitesini artırmanın maliyeti, yerleşime göre ya güvenlik
  marjından ya da yalnızca bellekten ödenir.
- **Savunma derinliği.** Guard çökerse korumanın tümü gider (1 çarpışma); sürücüdeki 300 ms'lik gözcü bunu
  0,56 m'lik duruşa çevirir. İkinci hat neredeyse bedavadır ve en yüksek getiriyi sağlar.

### 6.3 Hangi sorun hangi mimari karardan kaynaklandı?

| Ölçülen sorun | Kaynağı olan mimari karar | Kanıt |
|---|---|---|
| Kontrol jitter'ı 9 ms (yüksüz), 59–148 ms (yüklü) | Bütün düğümlerin tek executor iş parçacığını paylaşması | E1, E2 |
| Jitter p99 98 ms, CPU %98 | `rclpy`'de çok iş parçacıklı executor (GIL) | E1, E2 |
| Döngü yaşının koşudan koşuya 25–72 ms oynaması | Kontrolcü ve guard'ın eşzamanlanmamış ayrı zamanlayıcılarla çalışması (olay güdümlü zincir yerine) | E1, E9, E11 (30 koşu) |
| Bellek 5,8 kat | Düğüm başına ayrı Python süreci | E1 |
| 200 ms gecikmede görev 2,7 kat uzun, 400 ms'de duruyor | Kontrol döngüsünün ağ üzerinden kapatılması | E4 |
| İşlenen tarama 2 s eski | Yavaş abonede derin `KEEP_LAST` kuyruğu | E3, QoS |
| Hat gecikmesi 1,7 s | Darboğazda büyük FIFO kuyruğu | E6 |
| Lokalizasyon ölünce robot 3 m kör sürdü (guard yok) | Hata tespitinin yalnızca mesaj varlığına dayanması; kontrolcünün girdisinin tazeliğini denetlememesi | E7 |
| Guard ölünce çarpışma | Güvenlik işlevinin tek bileşende toplanması | E7 |
| İleri saat kaymasında harita güncellenmiyor | Tarama–konum eşlemesinin sensör damgasına güvenmesi | E8 |
| İlk plan 0,5 s geç | Görevin süreç açılışına göre başlatılması (uç nokta eşleşmesine göre değil) | E11 |
| Kayıplı hatta görev hiç başlamadı | Tek seferlik mesajın periyodik izlenen akışların dışında kalması | §5.12 |

### 6.4 Bir yapılandırma parametresinin teorik vaadi ile pratik etkisi

Görev metninin istediği karşılaştırmayı dört parametre için yapıyoruz; her biri deneysel veriye dayanır.

**(a) `reliability = RELIABLE` ve `history = KEEP_LAST(N)`.**
*Vaat:* "Mesajlar kaybolmaz; büyük kuyruk veri kaybını önler."
*Ölçülen:* Yavaş abonede RELIABLE ile BEST_EFFORT'un kayıp oranı aynıdır (%67,25 ve %67,25); derinliği 1'den 100'e
çıkarmak işlenen verinin yaşını 5 ms'den 1,3 s'ye çıkarır; görev içinde derinlik 20, taramaları 1,9 s eskitir ve konum
hatasını iki katına çıkarır.
*Neden:* RELIABLE'ın güvencesi kuyruğun içindeki örnekler içindir; `KEEP_LAST` dolunca en eski örnek sessizce
atılır ve bu protokol açısından kayıp değildir [4, 6]. Sensör verisinde amaç "her örneği almak" değil "en taze
örneği almak"tır; doğru ayar `KEEP_LAST(1)`'dir ve güvenilirlik türü ikincildir.

**(b) `deadline`.**
*Vaat:* "Veri zamanında gelmezse haber verir" — tazelik güvencesi gibi okunur.
*Ölçülen:* 50–400 ms sabit hat gecikmesi olan on iki koşunun hiçbirinde tek bir deadline olayı oluşmadı; robot
838 ms eski komutla sürülürken bile. Aynı politika paket kaybını (4 → 303 olay) ve kontrolcü çökmesini (157 ms'de)
doğru yakaladı. Lokalizasyon çöktüğünde ise yine hiç olay üretmedi, çünkü kontrolcü eski konumla yayınlamayı
sürdürdü.
*Neden:* Deadline ardışık örnekler **arasındaki süreyi** ölçer, örneğin **içeriğinin yaşını** değil [7]. Gecikme
aralığı değiştirmez; üst akıştaki bir hata da aralığı değiştirmez. Tazelik, içeriğin türediği ölçüm anını taşıyan
uygulama düzeyi bir damga (veri kökeni) ve ortak bir saat gerektirir [14]. Sistemimizde iki mekanizma birbirini
tamamlar: DDS olayları en hızlı dedektördür (134–157 ms), yaş denetimi ise DDS'in göremediği hataları yakalar
(300 ms).

**(c) Çok iş parçacıklı executor.**
*Vaat:* "Geri çağrımlar paralel çalışır; uzun bir geri çağrım diğerlerini bekletmez."
*Ölçülen:* `rclpy` ile jitter p99 9 → 98 ms, CPU %53 → %98, üç koşudan biri başarısız; 60 ms'lik yükte tek iş
parçacıklı executor görevi tamamlarken çok iş parçacıklı tamamlayamadı.
*Neden:* Vaat `rclcpp` için geçerlidir; Python'da GIL aynı anda tek iş parçacığının çalışmasına izin verir ve kilit
çekişmesi ek yük getirir. Bu platformda gerçek paralelliğin yolu süreç ayrımıdır (jitter p99 1,8 ms).

**(d) Paylaşımlı bellek taşıması (Fast DDS SHM).**
*Vaat:* "Aynı makinede kopyasız, en hızlı taşıma."
*Ölçülen:* Küçük mesajlı görev iş yükünde UDP ve Cyclone DDS ile ölçülebilir zamanlama farkı yok (jitter p99 1,76 /
1,82 / 1,78 ms); 512 kB'lık mesajlarda bile fark küçüktür (0,80–1,15 ms ve 1,20–1,22 ms). Buna karşılık açılış keşfi en yavaş
bu yapılandırmadadır (485 ms; UDP 244 ms; Cyclone 6,5 ms) ve sert öldürülen süreçlerin bıraktığı artıklar sonraki
koşuları bozar.
*Neden:* Kopyasız taşımanın kazancı mesaj boyutuyla orantılıdır; maliyeti (paylaşılan durumun yaşam döngüsü)
sabittir ve hata enjeksiyonu yapılan bir sistemde belirginleşir.

Ek olarak, işletim sistemi düzeyinde benzer bir örnek gördük: `timeBeginPeriod(1)` 1 ms zamanlayıcı çözünürlüğü
vaat eder; Windows 11'de bu istek arka plan süreçleri için yok sayılabildiğinden bazı koşularda jitter 13 ms'ye
çıkmış, süreç güç kısıtlamasından açıkça çıkarılınca sorun görülmemiştir (nedensellik kanıtlanmadı, bkz. §5.12).

### 6.5 Sınırlılıklar

- **Platform.** Ölçümler gerçek zamanlı olmayan bir işletim sisteminde (Windows 11) ve yorumlanan bir istemci
  kütüphanesiyle (`rclpy`) yapıldı. Mutlak değerler `rclcpp` + `PREEMPT_RT` ile daha küçük olur; çok iş parçacıklı
  executor sonucu `rclcpp`'ye genellenemez. Proje Linux'ta (Ubuntu) da çalışacak biçimde yazıldı fakat orada
  ölçüm yapılmadı.
- **Tek makine.** "Dağıtık" yerleşim aynı bilgisayardaki ayrı süreçlerdir; ağ, uygulama katmanında bir emülatörle
  modellenmiştir. Emülatör gecikme, jitter, kayıp, bant sınırı ve kesintiyi modelleyebilir; DDS'in gerçek bir
  kayıplı ağdaki yeniden gönderim ve keşif davranışını (ör. Wi-Fi'de çoklu yayın) modellemez. Saatler aynı makinede
  olduğundan senkronizasyon hatası yalnızca enjekte edilerek incelendi.
- **Tekrar sayısı.** E3–E8 tek tekrarlıdır. Bu deneylerdeki nitel sonuçlar (başarılı/başarısız, hangi dedektör)
  büyük etkilerdir, fakat sayısal değerlerin (ör. tespit 157 ms) dağılımı ölçülmemiştir.
- **Simülasyon.** Kinematik model; tekerlek kayması, eylemsizlik ve sensör gecikmesi yoktur. Duruş mesafeleri
  sabit 1 m/s² frenleme varsayar.
- **Guard'ın kendisi** biçimsel olarak doğrulanmamıştır ve aynı işlemcide, aynı dilde çalışır; gerçek bir robotta
  bu işlev ayrı bir güvenlik denetleyicisinde (ör. mikrodenetleyici) bulunmalıdır.

---

## 7. Sonuç ve gelecek çalışma

Algılama, lokalizasyon, haritalama, planlama ve kontrolü ayrı ROS 2 düğümlerinde çalıştıran; dört farklı yerleşimde
başlatılabilen; işlem yükü, ağ kusurları, düğüm çökmeleri, sensör kesintisi ve saat kayması enjekte edilebilen ve
bütün bunları ölçen bir sistem geliştirdik. 106 görev koşusu ve 28 mikro-kıyaslama koşusundan çıkan başlıca
sonuçlar:

1. **Merkezi yerleşim ortalamada hızlıdır, dağıtık yerleşim öngörülebilirdir.** Tek süreç döngü yaşını 32 ms'de
   ve belleği 117 MB'ta tutar; süreç başına düğüm kontrol jitter'ını 9 ms'den 1,8 ms'ye indirir ve başka bir düğümün
   120 ms'lik yükünden hiç etkilenmez, bedeli 5,8 kat bellektir.
2. **Kontrol döngüsünün nerede kapandığı, hangi DDS ya da QoS ayarının seçildiğinden daha belirleyicidir.**
   Döngü robotta kalırsa 400 ms gecikme ve %60 kayıp görevi etkilemez; ağ üzerinden kapanırsa 200 ms gecikme görevi
   2,7 kat uzatır.
3. **Mesajın gelmesi, verinin taze olduğu anlamına gelmez.** DDS Deadline gecikmeyi ve üst akış hatalarını
   göremez; veri kökeni damgasına dayanan yaş denetimi görür. İkisi birlikte kullanıldığında kontrolcü çökmesi
   157 ms'de, lokalizasyon çökmesi 300 ms'de tespit edildi ve robot 0,43–0,62 m'de durdu; koruma olmadan aynı
   hatalar 6 çarpışmaya ya da 3 m kör sürüşe yol açtı.
4. **Kuyruk büyütmek güvenilirlik sağlamaz, gecikme üretir.** Hem DDS kuyruğunda (derinlik 20 → 1,9 s eski tarama)
   hem ağ kuyruğunda (64 kB → 1,7 s) aynı sonuç ölçüldü.
5. **Hata toleransı katmanlıdır.** Kademeli bozulma (yavaşla, son planı izle), güvenli duruş, checkpoint ile
   kaldığı yerden devam ve guard'dan bağımsız sürücü gözcüsü birlikte çalışır. On iki çökme/donma senaryosunun
   tümünde görev tamamlandı; çarpışma yalnızca korumanın devre dışı olduğu iki koşuda oldu.

Gelecek çalışma: (i) aynı deney paketini Ubuntu + `PREEMPT_RT` üzerinde ve kontrol zinciri `rclcpp` ile yeniden
koşturmak; (ii) düğümleri gerçekten ayrı makinelere dağıtıp `tc netem` ve PTP/NTP ile ağ ve saat etkilerini gerçek
ortamda ölçmek; (iii) kontrolcü–guard zincirini olay güdümlü yaparak zamanlayıcı fazından gelen 0–50 ms'lik ek
gecikmeyi kaldırmak; (iv) tek tekrarlı deneyleri (E3–E8) çoğaltıp tespit sürelerinin dağılımını çıkarmak; (v)
tek seferlik mesajlar (hedef, kip) için uçtan uca onay eklemek; (vi) simülatörü Gazebo ile değiştirip aynı
düğümleri fizik tabanlı bir ortamda sınamak.

---

## 8. Kaynaklar

Kaynakların tam listesi, her birinin projede ne için kullanıldığı ve BibTeX kayıtları
[`references/README.md`](../references/README.md) ve [`references/references.bib`](../references/references.bib)
dosyalarındadır. Raporda atıf yapılanlar:

- [1] Macenski vd., "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, 2022.
- [4] OMG, *Data Distribution Service (DDS), Version 1.4*, 2015.
- [5] OMG, *DDSI-RTPS, Version 2.5*, 2022.
- [6] Open Robotics, "About Quality of Service settings," ROS 2 Documentation (Jazzy).
- [7] Open Robotics, "ROS QoS – Deadline, Liveliness, and Lifespan," ROS 2 Design.
- [8] Macenski vd., "Impact of ROS 2 Node Composition in Robotic Systems," *IEEE RA-L*, 2023.
- [10] Liu ve Layland, "Scheduling Algorithms for Multiprogramming in a Hard-Real-Time Environment," *JACM*, 1973.
- [11] Casini vd., "Response-Time Analysis of ROS 2 Processing Chains Under Reservation-Based Scheduling," *ECRTS*, 2019.
- [12] Tang vd., "Response Time Analysis and Priority Assignment of Processing Chains on ROS2 Executors," *RTSS*, 2020.
- [13] Blass vd., "A ROS 2 Response-Time Analysis Exploiting Starvation Freedom and Execution-Time Variance," *RTSS*, 2021.
- [14] Teper vd., "End-To-End Timing Analysis in ROS2," *RTSS*, 2022.
- [15] Bédard vd., "ros2_tracing," *IEEE RA-L*, 2022.
- [16] Lamport, "Time, Clocks, and the Ordering of Events in a Distributed System," *CACM*, 1978.
- [17] Mills vd., "Network Time Protocol Version 4," RFC 5905, 2010.
- [18] IEEE Std 1588-2019 (PTP).
- [19] Avižienis vd., "Basic Concepts and Taxonomy of Dependable and Secure Computing," *IEEE TDSC*, 2004.
- [20] Chandra ve Toueg, "Unreliable Failure Detectors for Reliable Distributed Systems," *JACM*, 1996.
- [21] Gettys ve Nichols, "Bufferbloat: Dark Buffers in the Internet," *CACM*, 2012.
- [22] Hemminger, "Network Emulation with NetEm," 2005.
- [23] Basiri vd., "Chaos Engineering," *IEEE Software*, 2016.
- [24] Thrun, Burgard, Fox, *Probabilistic Robotics*, MIT Press, 2005.
- [25] Hart, Nilsson, Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths," 1968.
- [26] Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," CMU-RI-TR-92-01, 1992.
- [27] Macenski vd., "Regulated Pure Pursuit for Robot Path Tracking," *Autonomous Robots*, 2023.
- [29] Elfes, "Using Occupancy Grids for Mobile Robot Perception and Navigation," *Computer*, 1989.
