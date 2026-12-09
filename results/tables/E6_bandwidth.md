**E6_bandwidth — Bant genisligi paylasimi: kuyruk boyu ve onceliklendirme** (tekrar: 1)

| Koşu | Görev başarısı | Yol noktası | Görev süresi [s] | Çarpışma | Uplink gecikme [ms] | Uplink düşen | Uplink [kbps] | Uplink kuyruk maks [kB] | Döngü veri yaşı ort. [ms] | NOMINAL [%] | SAFE_STOP [%] | Konum hatası RMS [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `cloud_unlimited` | 1/1 | 3/3 | 34.6 | 0.000 | 10.0 | 0.000 | 525.1 | 0.000 | 72.7 | 100.0 | 0.000 | 0.022 |
| `cloud_300k_fifo_q64` | 0/1 | 0/3 | 100.0 | 0.000 | 1694 | 1083 | 300.1 | 63.1 | – | 0.000 | 100.0 | 0.024 |
| `cloud_300k_fifo_q6` | 1/1 | 3/3 | 43.7 | 0.000 | 153.4 | 514.0 | 300.3 | 5.80 | 220.8 | 72.8 | 0.000 | 0.038 |
| `cloud_300k_prio_q6` | 1/1 | 3/3 | 46.8 | 0.000 | 91.4 | 449.0 | 299.9 | 5.10 | 140.6 | 100.0 | 0.000 | 0.072 |
