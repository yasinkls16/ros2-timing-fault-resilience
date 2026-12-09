**E9_dds_vendor — DDS uygulamasi ve tasima katmani: Fast DDS (SHM / UDP) ve Cyclone DDS** (tekrar: 3)

| Koşu | Görev başarısı | Görev süresi [s] | Döngü veri yaşı ort. [ms] | Döngü veri yaşı p95 [ms] | Döngü veri yaşı maks [ms] | Kontrol jitter p99 [ms] | CPU toplam [% çekirdek] | Bellek (RSS) [MB] |
|---|---|---|---|---|---|---|---|---|
| `fastdds` | 3/3 | 34.5 ± 0.1 | 51.8 ± 22.5 | 67.1 ± 22.2 | 71.3 ± 18.1 | 1.76 ± 0.10 | 53.2 ± 4.0 | 678.5 ± 0.7 |
| `fastdds_udp` | 3/3 | 34.3 ± 0.2 | 56.9 ± 10.9 | 73.8 ± 12.1 | 78.4 ± 11.8 | 1.82 ± 0.03 | 54.0 ± 4.6 | 654.7 ± 0.8 |
| `cyclonedds` | 3/3 | 34.2 ± 0.2 | 50.4 ± 19.4 | 67.2 ± 20.3 | 71.7 ± 16.2 | 1.78 ± 0.11 | 60.4 ± 3.5 | 578.7 ± 3.3 |
