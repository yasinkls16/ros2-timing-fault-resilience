**E7_node_crash — Dugum cokmesi ve yeniden baslatma: tespit, guvenli tepki, toparlanma** (tekrar: 1)

| Koşu | Görev başarısı | Görev süresi [s] | Çarpışma | En küçük açıklık [m] | Tespit [ms] | Tespit nedeni | SAFE_STOP [ms] | Duruş mesafesi [m] | 3 sn içinde kat edilen [m] | Toparlanma [ms] |
|---|---|---|---|---|---|---|---|---|---|---|
| `kill_controller` | 1/1 | 41.8 | 0.000 | 0.323 | 156.6 | qos_event | 457.4 | 0.429 | 0.429 | 3214 |
| `kill_controller_noguard` | 1/1 | 42.2 | 6.00 | 0.009 | – | – | – | 4.73 | 2.95 | – |
| `kill_localization` | 1/1 | 42.7 | 0.000 | 0.286 | 299.8 | cmd_aging | 700.6 | 0.617 | 0.617 | 4201 |
| `kill_localization_noguard` | 1/1 | 41.4 | 0.000 | 0.126 | – | – | – | – | 2.97 | – |
| `kill_perception` | 1/1 | 44.9 | 0.000 | 0.322 | 3727 | pose_uncertain | – | – | 2.97 | 4295 |
| `kill_mapping` | 1/1 | 34.1 | 0.000 | 0.323 | – | – | – | – | 2.81 | – |
| `kill_planner` | 1/1 | 43.1 | 0.000 | 0.285 | – | – | – | – | 2.82 | – |
| `kill_mission` | 1/1 | 43.8 | 0.000 | 0.322 | – | – | – | – | 2.82 | – |
| `kill_guard_nowatchdog` | 1/1 | 43.7 | 1.00 | 0.009 | – | – | – | 4.52 | 2.93 | – |
| `kill_guard_basewatchdog` | 1/1 | 41.5 | 0.000 | 0.281 | – | – | – | 0.558 | 0.558 | – |
| `freeze_controller` | 1/1 | 38.7 | 0.000 | 0.272 | 134.3 | qos_event | 433.0 | 0.429 | 0.429 | 2081 |
| `freeze_localization` | 1/1 | 38.7 | 0.000 | 0.289 | 306.1 | cmd_aging | 707.1 | 0.588 | 0.588 | 2107 |
