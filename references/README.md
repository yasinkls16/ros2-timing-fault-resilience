# Araştırma Kaynakları ve Referanslar

Raporda (`docs/rapor.md`) ve README'de `[n]` biçiminde atıf yapılan kaynaklar. BibTeX karşılıkları
[`references.bib`](references.bib) dosyasındadır.

## ROS 2, DDS ve QoS

| # | Kaynak | Projede ne için kullanıldı |
|---|---|---|
| [1] | S. Macenski, T. Foote, B. Gerkey, C. Lalancette, W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, 7(66), 2022. | ROS 2 mimarisi, DDS tabanlı iletişim, QoS, yaşam döngüsü, bileşim (composition) |
| [2] | Y. Maruyama, S. Kato, T. Azumi, "Exploring the performance of ROS2," *Proc. EMSOFT*, 2016. | ROS 1 / ROS 2 ve DDS uygulamalarının gecikme–throughput ölçüm yöntemi; mesaj boyutu etkisi |
| [3] | T. Kronauer, J. Pohlmann, M. Matthé, T. Smejkal, G. Fettweis, "Latency Analysis of ROS2 Multi-Node Systems," *IEEE MFI*, 2021. | Çok düğümlü zincirde uçtan uca gecikmenin bileşenlere ayrılması; DDS ve QoS etkisi |
| [4] | Object Management Group, *Data Distribution Service (DDS), Version 1.4*, 2015. | QoS politikalarının (Reliability, History, Deadline, Liveliness, Durability) tanımı ve uyumluluk kuralları |
| [5] | Object Management Group, *The Real-time Publish-Subscribe Protocol DDS Interoperability Wire Protocol (DDSI-RTPS), Version 2.5*, 2022. | Keşif (discovery), güvenilirlik mekanizması (heartbeat/ACKNACK) |
| [6] | Open Robotics, "About Quality of Service settings," ROS 2 Documentation (Jazzy). https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html | QoS profilleri, uyumluluk tablosu, QoS olayları |
| [7] | Open Robotics, "ROS QoS – Deadline, Liveliness, and Lifespan," ROS 2 Design. https://design.ros2.org/articles/qos_deadline_liveliness_lifespan.html | Deadline ve Liveliness politikalarının anlamı ve sınırları |
| [8] | S. Macenski, A. Soragna, M. Carroll, Z. Ge, "Impact of ROS 2 Node Composition in Robotic Systems," *IEEE Robotics and Automation Letters*, 8(7), 2023. | Tek süreç (composition) ile çok süreç yerleşiminin kaynak ve gecikme karşılaştırması |
| [9] | J. Park, R. Delgado, B. W. Choi, "Real-Time Characteristics of ROS 2.0 in Multiagent Robot Systems: An Empirical Study," *IEEE Access*, 8, 2020. | ROS 2'nin gerçek zamanlı davranışının deneysel ölçümü |

## Gerçek zamanlı zamanlama ve uçtan uca zamanlama analizi

| # | Kaynak | Projede ne için kullanıldı |
|---|---|---|
| [10] | C. L. Liu, J. W. Layland, "Scheduling Algorithms for Multiprogramming in a Hard-Real-Time Environment," *Journal of the ACM*, 20(1), 1973. | Periyodik görev modeli, sabit öncelikli zamanlama, kullanım (utilization) sınırı |
| [11] | D. Casini, T. Blaß, I. Lütkebohle, B. B. Brandenburg, "Response-Time Analysis of ROS 2 Processing Chains Under Reservation-Based Scheduling," *Proc. ECRTS*, 2019. | ROS 2 executor'ının zamanlama modeli; geri çağrım (callback) zincirlerinin yanıt süresi |
| [12] | Y. Tang, Z. Feng, N. Guan, X. Jiang, M. Lv, Q. Deng, W. Yi, "Response Time Analysis and Priority Assignment of Processing Chains on ROS2 Executors," *Proc. RTSS*, 2020. | Executor içinde zincir önceliklendirme |
| [13] | T. Blass, D. Casini, S. Bozhko, B. B. Brandenburg, "A ROS 2 Response-Time Analysis Exploiting Starvation Freedom and Execution-Time Variance," *Proc. RTSS*, 2021. | Tek iş parçacıklı executor'da açlık (starvation) ve yürütme süresi değişkenliği |
| [14] | H. Teper, M. Günzel, N. Ueter, G. von der Brüggen, J.-J. Chen, "End-To-End Timing Analysis in ROS2," *Proc. RTSS*, 2022. | Uçtan uca "maksimum veri yaşı" (data age) ve "tepki süresi" kavramlarının ayrımı |
| [15] | C. Bédard, I. Lütkebohle, M. Dagenais, "ros2_tracing: Multipurpose Low-Overhead Framework for Real-Time Tracing of ROS 2," *IEEE Robotics and Automation Letters*, 7(3), 2022. | Düşük yüklü izleme; kendi zaman damgası tabanlı ölçümümüzün alternatifi |

## Dağıtık sistemler, zaman senkronizasyonu ve hata toleransı

| # | Kaynak | Projede ne için kullanıldı |
|---|---|---|
| [16] | L. Lamport, "Time, Clocks, and the Ordering of Events in a Distributed System," *Communications of the ACM*, 21(7), 1978. | Dağıtık sistemde ortak zaman kavramının sınırları |
| [17] | D. Mills, J. Martin, J. Burbank, W. Kasch, "Network Time Protocol Version 4: Protocol and Algorithms Specification," RFC 5905, IETF, 2010. | NTP ile saat senkronizasyonu ve erişilebilir doğruluk |
| [18] | IEEE, *IEEE Standard for a Precision Clock Synchronization Protocol for Networked Measurement and Control Systems*, IEEE Std 1588-2019. | PTP; sensör füzyonu için alt-milisaniye senkronizasyon |
| [19] | A. Avižienis, J.-C. Laprie, B. Randell, C. Landwehr, "Basic Concepts and Taxonomy of Dependable and Secure Computing," *IEEE Trans. Dependable and Secure Computing*, 1(1), 2004. | Hata (fault) – yanılgı (error) – arıza (failure) ayrımı; hata toleransı teknikleri sınıflaması |
| [20] | T. D. Chandra, S. Toueg, "Unreliable Failure Detectors for Reliable Distributed Systems," *Journal of the ACM*, 43(2), 1996. | Zaman aşımına dayalı hata dedektörlerinin kaçınılmaz ödünleşimi (tespit hızı / yanlış alarm) |
| [21] | J. Gettys, K. Nichols, "Bufferbloat: Dark Buffers in the Internet," *Communications of the ACM*, 55(1), 2012. | Büyük kuyrukların gecikmeyi büyütmesi (E6 deneyinin kuramsal karşılığı) |
| [22] | S. Hemminger, "Network Emulation with NetEm," *Proc. linux.conf.au*, 2005. | Gecikme/kayıp enjeksiyonunun standart aracı; bağlantı emülatörümüzün modellediği davranışlar |
| [23] | A. Basiri, N. Behnam, R. de Rooij, L. Hochstein, L. Kosewski, J. Reynolds, C. Rosenthal, "Chaos Engineering," *IEEE Software*, 33(3), 2016. | Bilinçli hata enjeksiyonu ile dayanıklılığın deneysel doğrulanması yaklaşımı |

## Robotik algoritmalar

| # | Kaynak | Projede ne için kullanıldı |
|---|---|---|
| [24] | S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005. | EKF lokalizasyonu (menzil–kerteriz ölçüm modeli), log-odds doluluk ızgarası, odometri hareket modeli |
| [25] | P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths," *IEEE Trans. Systems Science and Cybernetics*, 4(2), 1968. | A* yol planlama |
| [26] | R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," Carnegie Mellon University, Robotics Institute, Tech. Rep. CMU-RI-TR-92-01, 1992. | Pure Pursuit yol takibi |
| [27] | S. Macenski, S. Singh, F. Martín, J. Ginés, "Regulated Pure Pursuit for Robot Path Tracking," *Autonomous Robots*, 47, 2023. | Eğrilik ve yakınlığa göre hız regülasyonu |
| [28] | S. Macenski, F. Martín, R. White, J. G. Clavero, "The Marathon 2: A Navigation System," *Proc. IEEE/RSJ IROS*, 2020. | Nav2 mimarisi: yaşam döngüsü yönetimi, davranış ağaçları; kendi mimarimizle karşılaştırma |
| [29] | A. Elfes, "Using Occupancy Grids for Mobile Robot Perception and Navigation," *Computer*, 22(6), 1989. | Doluluk ızgarası haritalama |

## Yazılım ve araçlar

| Araç | Sürüm / Kaynak |
|---|---|
| ROS 2 Jazzy Jalisco | https://docs.ros.org/en/jazzy/ |
| RoboStack (conda-forge üzerinde ROS 2) | https://robostack.github.io/ |
| pixi paket yöneticisi | https://pixi.sh/ |
| eProsima Fast DDS | https://fast-dds.docs.eprosima.com/ |
| Eclipse Cyclone DDS | https://cyclonedds.io/ |
