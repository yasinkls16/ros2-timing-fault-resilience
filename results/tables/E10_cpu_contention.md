**E10_cpu_contention — Islemci cekismesi: cekirdek kisiti, arka plan yuku ve surec onceligi** (tekrar: 2)

| Koşu | Görev başarısı | Görev süresi [s] | Çarpışma | Kontrol jitter ort. [ms] | Kontrol jitter p99 [ms] | Kontrol jitter maks [ms] | Döngü veri yaşı p95 [ms] | Döngü veri yaşı maks [ms] | DEGRADED [%] | SAFE_STOP [%] |
|---|---|---|---|---|---|---|---|---|---|---|
| `cores2_idle` | 2/2 | 34.3 | 0.000 | 0.587 ± 0.030 | 1.94 ± 0.08 | 2.69 ± 0.30 | 59.4 ± 1.9 | 75.6 ± 22.0 | 0.000 | 0.000 |
| `cores2_stress` | 0/2 | 100.0 ± 0.0 | 0.000 | 32.3 ± 1.8 | 474.7 ± 43.6 | 846.7 ± 131.8 | 408.7 ± 32.3 | 679.0 ± 5.5 | 52.3 ± 7.3 | 43.2 ± 8.4 |
| `cores2_stress_prio` | 2/2 | 35.6 ± 0.7 | 0.000 | 0.652 ± 0.112 | 1.81 ± 0.00 | 39.1 ± 52.5 | 44.9 ± 10.0 | 158.5 ± 149.3 | 1.84 ± 2.60 | 0.000 |
