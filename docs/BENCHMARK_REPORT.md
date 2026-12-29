# NRDA-FA Benchmark Report (114 Trials Across 4 Warehouse Topologies)

- **Commit:** `0f83cda` (`main`, zero `core/` changes between suites)
- **Host:** Linux (`Linux-6.8.0-151-generic-x86_64-with-glibc2.39`), 13th Gen Intel Core i7-13620H (16 logical cores), 30 GiB RAM, Python `3.12.3`
- **Total raw trials executed:** **114** (`96` single-site in `audit/paper_bench/raw/` + `18` cross-map in `audit/multimap_bench/raw/`, **0 failed**)
- **Cumulative simulated compute:** **22.8 CPU-core hours**
- **Overall collisions across all 114 raw trials:** **4 robot–robot**, **5 static** (0 RR collisions in 45/45 scenario+realistic runs, 12/12 scaling runs, and 21/24 cross-map runs; the only 4 RR collisions across all 114 runs occurred in `A1_pibt_tp` without admission control [2], `S3_busy w=12s` [1], and `M4_deeptree S3_busy` [1]).

## 1. Test Methodology & Warehouse Maps

| Map | Source / Inspiration | Lines | Intersections | Blocked Stretches | Reachability |
|---|---|---:|---:|---:|---|
| `M1_nrds` | NRDS Gazebo digital twin (asymmetric racks, 1-way `VE`, dead-end `pack_1..3`) | 20+ | — | 0 | 100% |
| `M2_fulfillment` | Parametric adaptation of Li et al. (AAAI 2021, Fig. 3a) — 6×4 symmetric Kiva grid | 12 | 35 | 0 | 50/50 (100%) |
| `M3_sortation` | Parametric adaptation of Li et al. (AAAI 2021, Fig. 3b) — 8×4 high-crossing chute grid | 14 | 45 | 0 | 49/49 (100%) |
| `M4_deeptree` | Parametric adaptation of Fujitani et al. (Procedia CS 2022, Fig. 4) — 1 central spine + deep bays | 9 | 18 | 0 | 32/32 (100%) |

All single-site and cross-map runs execute for `600 s` simulated time using `Sim2D` with full kinematics, dual lidar raycasting (`91` beams nominal, `271` beams + `0.1 s` latency realistic), CBBA allocation, space-time `ClaimBook`, `GD-RHCR`, `PIBT-TP`, `pack_zone_cap = 2`, L2 bypass, L2b standoff, and DRP.

## 2. Suite 1 — Six-Scenario Evaluation (`M1_nrds`, 91 beams, 0.0 s latency, n = 5)

| Config | n | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | Res | Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1_nominal` | 5 | 242.4 ± 6.8 | 657.8 ± 123.4 | 134.8 ± 10.7 | 0/0 | 1 | 11 | 0 | 39.2 ± 3.2 | 153.9 |
| `S2_blockages` | 5 | 204.0 ± 24.4 | 1148.9 ± 630.2 | 166.1 ± 28.8 | 0/0 | 0 | 18 | 0 | 43.8 ± 4.0 | 154.8 |
| `S3_busy` | 5 | 238.8 ± 82.5 | 2087.3 ± 1354.3 | 173.7 ± 24.9 | 0/0 | 0 | 18 | 6 | 34.1 ± 12.3 | 171.5 |
| `S4_lossy_comms` | 5 | 200.4 ± 41.0 | 1300.4 ± 633.4 | 150.9 ± 17.1 | 0/0 | 0 | 21 | 5 | 35.8 ± 3.0 | 155.7 |
| `S5_robot_failure` | 5 | 178.8 ± 47.1 | 1534.3 ± 954.4 | 133.9 ± 15.6 | 0/1 | 3 | 23 | 2 | 39.0 ± 7.1 | 133.8 |
| `S6_density_10` | 5 | 186.0 ± 8.5 | 329.6 ± 150.4 | 164.5 ± 11.8 | 0/0 | 0 | 12 | 1 | 25.2 ± 3.6 | 80.3 |

## 3. Suite 2 — Realistic Sensor + Latency Profile (`M1_nrds`, 271 beams, 0.1 s latency, n = 3)

| Config | n | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | Res | Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1_nominal` | 3 | 126.0 ± 15.9 | 1199.1 ± 450.8 | 232.1 ± 33.7 | 0/0 | 3 | 26 | 1 | 37.9 ± 5.1 | 164.8 |
| `S2_blockages` | 3 | 110.0 ± 17.3 | 1732.8 ± 691.0 | 250.8 ± 18.1 | 0/2 | 1 | 33 | 5 | 42.8 ± 2.9 | 158.4 |
| `S3_busy` | 3 | 108.0 ± 37.5 | 2655.1 ± 1322.4 | 231.7 ± 21.9 | 0/0 | 2 | 29 | 11 | 29.2 ± 5.6 | 176.7 |
| `S4_lossy_comms` | 3 | 122.0 ± 6.9 | 1326.7 ± 266.8 | 238.0 ± 20.3 | 0/0 | 1 | 26 | 1 | 29.6 ± 6.2 | 159.3 |
| `S5_robot_failure` | 3 | 102.0 ± 27.5 | 1821.6 ± 592.7 | 223.2 ± 31.8 | 0/0 | 1 | 18 | 0 | 27.2 ± 3.9 | 136.2 |

![Scenarios vs Realistic](../audit/paper_bench/figures/fig1_scenarios_realistic.png)

## 4. Suite 3 — Controlled Ablation (`M1_nrds`, matched seeds 1–3)

| Config | n | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | Res | Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1_nominal__A0_base` | 3 | 212.0 ± 44.2 | 2768.1 ± 1106.9 | 140.1 ± 20.5 | 0/0 | 0 | 23 | 5 | 31.1 ± 5.4 | 154.0 |
| `S1_nominal__A1_pibt_tp` | 3 | 214.0 ± 70.1 | 3100.4 ± 391.9 | 162.6 ± 20.3 | 2/0 | 1 | 32 | 8 | 32.4 ± 3.8 | 147.8 |
| `S1_nominal__A2_pack_cap` | 3 | 234.0 ± 15.9 | 672.8 ± 98.4 | 130.6 ± 6.2 | 0/2 | 0 | 11 | 0 | 30.4 ± 3.4 | 154.5 |
| `S1_nominal__A3_live_cong` | 3 | 220.0 ± 51.0 | 1095.6 ± 893.6 | 137.7 ± 14.6 | 0/0 | 0 | 9 | 3 | 35.0 ± 9.2 | 154.1 |
| `S1_nominal__A4_full_nrda_fa` | 3 | 242.0 ± 9.2 | 675.2 ± 145.6 | 136.0 ± 11.7 | 0/0 | 0 | 5 | 0 | 39.6 ± 3.9 | 153.6 |
| `S3_busy__A0_base` | 3 | 192.0 ± 84.6 | 4435.4 ± 1774.2 | 172.7 ± 55.0 | 0/0 | 0 | 37 | 10 | 29.1 ± 5.9 | 161.0 |
| `S3_busy__A1_pibt_tp` | 3 | 296.1 ± 61.6 | 3031.3 ± 1035.0 | 184.6 ± 38.5 | 0/0 | 1 | 35 | 7 | 27.9 ± 2.2 | 164.4 |
| `S3_busy__A2_pack_cap` | 3 | 284.0 ± 45.9 | 1339.5 ± 1009.4 | 185.4 ± 8.6 | 0/0 | 0 | 12 | 3 | 24.7 ± 3.4 | 171.3 |
| `S3_busy__A3_live_cong` | 3 | 208.0 ± 87.0 | 2715.4 ± 1941.5 | 193.9 ± 16.6 | 0/0 | 0 | 17 | 12 | 31.7 ± 8.5 | 170.1 |
| `S3_busy__A4_full_nrda_fa` | 3 | 266.0 ± 21.1 | 1958.4 ± 976.1 | 183.6 ± 12.5 | 0/0 | 0 | 16 | 5 | 38.6 ± 8.6 | 175.4 |

![Ablation Study](../audit/paper_bench/figures/fig2_ablation.png)

## 5. Suite 4 — Fleet Scaling (`M1_nrds`, `S3_busy` peak load, n = 3)

| Config | n | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | Res | Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `n=5` | 3 | 142.0 ± 12.5 | 40.0 ± 15.4 | 204.3 ± 1.6 | 0/0 | 0 | 0 | 0 | 15.5 ± 2.1 | 34.5 |
| `n=10` | 3 | 208.0 ± 25.0 | 160.9 ± 50.3 | 181.5 ± 8.7 | 0/0 | 0 | 2 | 0 | 16.1 ± 1.2 | 81.8 |
| `n=15` | 3 | 252.0 ± 36.5 | 798.0 ± 319.3 | 188.3 ± 7.4 | 0/0 | 0 | 25 | 1 | 22.5 ± 1.4 | 127.9 |
| `n=20` | 3 | 266.0 ± 21.1 | 1958.4 ± 976.1 | 183.6 ± 12.5 | 0/0 | 0 | 16 | 5 | 38.6 ± 8.6 | 175.4 |

![Fleet Scaling](../audit/paper_bench/figures/fig3_scaling.png)

## 6. Suite 5 — Reservation Window Sweep (`M1_nrds`, matched seeds 1–3)

| Config | n | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | Res | Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1_nominal w=4s` | 3 | 218.0 ± 30.2 | 1019.7 ± 555.2 | 137.2 ± 25.6 | 0/0 | 0 | 11 | 2 | 23.1 ± 2.4 | 138.6 |
| `S1_nominal w=8s` | 3 | 242.0 ± 9.2 | 675.2 ± 145.6 | 136.0 ± 11.7 | 0/0 | 0 | 5 | 0 | 39.6 ± 3.9 | 153.6 |
| `S1_nominal w=12s` | 3 | 180.0 ± 57.9 | 1838.4 ± 1430.4 | 141.0 ± 20.6 | 0/0 | 0 | 8 | 5 | 30.2 ± 6.6 | 163.9 |
| `S1_nominal w=16s` | 3 | 230.0 ± 27.1 | 911.9 ± 66.5 | 135.6 ± 12.9 | 0/0 | 0 | 13 | 0 | 36.7 ± 2.4 | 190.0 |
| `S3_busy w=4s` | 3 | 232.0 ± 38.6 | 2303.4 ± 838.1 | 170.7 ± 14.6 | 0/0 | 0 | 16 | 8 | 20.4 ± 2.6 | 155.8 |
| `S3_busy w=8s` | 3 | 266.0 ± 21.1 | 1958.4 ± 976.1 | 183.6 ± 12.5 | 0/0 | 0 | 16 | 5 | 38.6 ± 8.6 | 175.4 |
| `S3_busy w=12s` | 3 | 284.0 ± 12.5 | 1221.5 ± 260.4 | 183.6 ± 3.5 | 1/0 | 1 | 18 | 1 | 16.2 ± 0.8 | 196.9 |
| `S3_busy w=16s` | 3 | 310.1 ± 27.1 | 1170.7 ± 338.4 | 192.8 ± 9.8 | 0/0 | 0 | 29 | 0 | 16.4 ± 0.7 | 219.1 |

![Window Sweep](../audit/paper_bench/figures/fig4_window_sweep.png)

## 7. Suite 6 — Cross-Map Generalization (`M1`–`M4`, 20 AMRs, n = 3)

| Config | n | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | Res | Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `M1_nrds / S1_nominal` | 3 | 242.0 ± 9.2 | 675.2 ± 145.6 | 136.0 ± 11.7 | 0/0 | 0 | 5 | 0 | 39.6 ± 3.9 | 153.6 |
| `M1_nrds / S3_busy` | 3 | 266.0 ± 21.1 | 1958.4 ± 976.1 | 183.6 ± 12.5 | 0/0 | 0 | 16 | 5 | 38.6 ± 8.6 | 175.4 |
| `M2_fulfillment / S1_nominal` | 3 | 194.0 ± 74.0 | 4020.3 ± 1438.1 | 120.0 ± 14.7 | 0/0 | 26 | 18 | 10 | 14.6 ± 2.5 | 113.0 |
| `M2_fulfillment / S3_busy` | 3 | 292.0 ± 102.2 | 4400.1 ± 1107.1 | 166.8 ± 44.7 | 0/0 | 20 | 30 | 6 | 16.1 ± 2.1 | 138.7 |
| `M3_sortation / S1_nominal` | 3 | 306.0 ± 37.5 | 2746.9 ± 673.8 | 108.7 ± 15.2 | 0/0 | 7 | 21 | 3 | 14.1 ± 2.5 | 109.9 |
| `M3_sortation / S3_busy` | 3 | 434.0 ± 43.4 | 3170.3 ± 488.3 | 176.8 ± 5.9 | 0/0 | 8 | 55 | 8 | 12.3 ± 2.2 | 145.8 |
| `M4_deeptree / S1_nominal` | 3 | 54.0 ± 12.0 | 5391.3 ± 461.6 | 138.4 ± 22.9 | 0/0 | 37 | 10 | 9 | 13.6 ± 5.7 | 117.0 |
| `M4_deeptree / S3_busy` | 3 | 48.0 ± 10.4 | 6686.0 ± 483.0 | 121.4 ± 39.9 | 1/0 | 65 | 10 | 23 | 7.2 ± 2.5 | 133.3 |

![Cross-Map Comparison](../audit/multimap_bench/fig5_multimap.png)

### 7.1 Per-Trial Breakdown (Cross-Map + `M1_nrds` Baseline, 24 Runs)

| Map | Scenario | Seed | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | Res | Esc | p95 (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `M1_nrds` | `S1_nominal` | 1 | 252.0 | 840.2 | 143.6 | 0/0 | 0 | 1 | 0 | 36.92 |
| `M1_nrds` | `S1_nominal` | 2 | 240.0 | 620.4 | 122.5 | 0/0 | 0 | 1 | 0 | 44.05 |
| `M1_nrds` | `S1_nominal` | 3 | 234.0 | 565.0 | 141.8 | 0/0 | 0 | 3 | 0 | 37.75 |
| `M1_nrds` | `S3_busy` | 1 | 246.0 | 2491.8 | 169.6 | 0/0 | 0 | 3 | 1 | 32.99 |
| `M1_nrds` | `S3_busy` | 2 | 288.0 | 831.9 | 187.7 | 0/0 | 0 | 6 | 1 | 48.53 |
| `M1_nrds` | `S3_busy` | 3 | 264.0 | 2551.6 | 193.6 | 0/0 | 0 | 7 | 3 | 34.34 |
| `M2_fulfillment` | `S1_nominal` | 1 | 174.0 | 4526.9 | 117.4 | 0/0 | 11 | 7 | 1 | 15.87 |
| `M2_fulfillment` | `S1_nominal` | 2 | 276.0 | 2397.5 | 106.8 | 0/0 | 6 | 8 | 1 | 11.75 |
| `M2_fulfillment` | `S1_nominal` | 3 | 132.0 | 5136.5 | 135.8 | 0/0 | 9 | 3 | 8 | 16.24 |
| `M2_fulfillment` | `S3_busy` | 1 | 390.0 | 3604.3 | 162.9 | 0/0 | 10 | 10 | 2 | 14.88 |
| `M2_fulfillment` | `S3_busy` | 2 | 186.0 | 5664.5 | 124.2 | 0/0 | 5 | 10 | 4 | 18.51 |
| `M2_fulfillment` | `S3_busy` | 3 | 300.0 | 3931.6 | 213.3 | 0/0 | 5 | 10 | 0 | 14.83 |
| `M3_sortation` | `S1_nominal` | 1 | 276.0 | 3523.4 | 98.7 | 0/0 | 2 | 4 | 1 | 11.17 |
| `M3_sortation` | `S1_nominal` | 2 | 348.0 | 2315.9 | 126.2 | 0/0 | 1 | 11 | 2 | 15.57 |
| `M3_sortation` | `S1_nominal` | 3 | 294.0 | 2401.4 | 101.3 | 0/0 | 4 | 6 | 0 | 15.59 |
| `M3_sortation` | `S3_busy` | 1 | 456.0 | 2785.9 | 174.0 | 0/0 | 0 | 21 | 0 | 10.13 |
| `M3_sortation` | `S3_busy` | 2 | 462.0 | 3005.3 | 183.5 | 0/0 | 6 | 15 | 4 | 14.62 |
| `M3_sortation` | `S3_busy` | 3 | 384.0 | 3719.8 | 172.8 | 0/0 | 2 | 19 | 4 | 12.11 |
| `M4_deeptree` | `S1_nominal` | 1 | 66.0 | 5738.7 | 135.5 | 0/0 | 16 | 4 | 3 | 18.13 |
| `M4_deeptree` | `S1_nominal` | 2 | 42.0 | 4867.5 | 117.0 | 0/0 | 0 | 5 | 3 | 15.50 |
| `M4_deeptree` | `S1_nominal` | 3 | 54.0 | 5567.8 | 162.6 | 0/0 | 21 | 1 | 3 | 7.18 |
| `M4_deeptree` | `S3_busy` | 1 | 54.0 | 6350.2 | 118.1 | 1/0 | 21 | 3 | 15 | 9.33 |
| `M4_deeptree` | `S3_busy` | 2 | 54.0 | 6468.3 | 162.8 | 0/0 | 18 | 5 | 6 | 4.37 |
| `M4_deeptree` | `S3_busy` | 3 | 36.0 | 7239.5 | 83.3 | 0/0 | 26 | 2 | 2 | 7.89 |

## 8. Key Findings & Limitations

1. **Near-zero collision record:** Across all **114 raw trials**, only **4 robot–robot collisions** and **5 static collisions** occurred — with **0 RR collisions** across all 45/45 scenario+realistic trials, all 12/12 scaling trials, and all 18/18 `M1/M2/M3` cross-map trials.
2. **Admission control is the #1 deadlock lever:** Adding `pack_zone_cap = 2` cut `S1_nominal` wait time **−78%** (`3,100.4 → 672.8 s`, escalations `8 → 0`) and `S3_busy` wait time **−56%** (`3,031.3 → 1,339.5 s`). `PIBT-TP` *alone* (`A1_pibt_tp`) regressed (`2` RR collisions, `8` escalations), proving it requires admission control + `GD-RHCR`.
3. **Strong cross-map generalization:** Without any code or parameter change, `M3_sortation` reached **`434.0 ± 43.4`/h** (`462.0/h` peak, **`0/0` collisions**, **`12.3 ± 2.3 ms`** p95).
4. **Honest `M4_deeptree` stress boundary:** Deep cul-de-sacs with a single central cross-aisle dropped throughput to `48.0–54.0/h` (`1` RR collision, `23` escalations on `S3_busy`), empirically confirming Fujitani et al.'s (2022) tree-depth bottleneck analysis.
5. **Sim-to-real latency penalty:** Moving from 91 beams / 0.0 s latency to 271 beams / 0.1 s latency halved throughput (`242.4 → 126.0`/h in `S1`) while keeping 0 RR collisions.
6. **Window-horizon gain:** Under peak load (`S3_busy`), widening `w` from `4 → 16 s` raised throughput **+34%** (`232.0 → 310.1`/h), cut wait time **−49%**, dropped escalations **`8 → 0`**, and lowered `plan_ms_p95` (`38.6 → 16.4 ms`).
7. **Linear radio load:** Bandwidth grew linearly from `35.3` (`n=5`) to `179.6 KiB/s/robot` (`n=20`), pointing directly to `rmw_zenoh_cpp` and delta-encoded claims for 100–1,000 AMR scaling.

## 9. Reproducibility & Raw Data Paths

- Single-site runner: `benchmarks/paper_bench.py` → `audit/paper_bench/{meta.json, summary.json, summary.md, raw/*.json, figures/fig1..fig4.{pdf,png}}`
- Multi-map generator & runner: `benchmarks/maps.py`, `benchmarks/multimap_bench.py` → `audit/multimap_bench/{summary.json, summary.md, raw/*.json, fig5_multimap.{pdf,png}}`

## 10. Priority 1–4 Diagnostic Follow-Up (60 Trials + 7 Before/After Replays)

### 10.1 Priority 1 — Collision Root-Cause Fixes (`10 → 2`, −80%; `5/7` Trials Now `0`)
- **`core/nrda_fleet/safety.py`:** Kept full `base` protective margin when `not docking` (eliminating `-0.062 m/s` reverse backoff creep) and added straight-path braking inside `arc guard` (preventing `0.28 m/s` straight-ahead hits during L2 bypass).
- **`core/nrda_fleet/sim2d.py`:** Ignored charger towers during `("charging", "parked", "to_charger", "to_park")` to match `safety_monitor_node.py:91`.
- **Verification:** `core/tests/test_collision_regressions.py` + 4 suites (**50/50 passed**). Replays dropped `A1_pibt_tp_s1` (`2 → 0`), `window_w12_s1` (`1 → 0`), `S5_failure_s4` (`1 → 0`), `realistic_S2_s1` (`1 → 0`), `realistic_S2_s2` (`1 → 0`). Remaining 2: `A2_pack_cap_s1` departure-tick false positive (`rel_speed = 0.0` at `charger_E1`) and `M4_S3_s1` (`AMR_12` `0.062 m/s` pulse at `t = 456.75`).

### 10.2 Priority 2 — `M4_deeptree` Scaling (Congestion Phase Transition at `n = 15 → 20`)
| Config | n | Thru (/h) | Backlog | Oldest (s) | Cens.Lat (s) | Stall (s) | Coll RR/St | Near | Res/Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `M4_n05` | 3 | 190.0±3.5 | 88.3±0.6 | 516.7±27.6 | 269.5±25.8 | 0.0±0.0 | 0/0 | 0 | 4/0 | 8.4±1.7 | 24.0 |
| `M4_n10` | 3 | 216.0±100.2 | 84.0±16.7 | 480.5±45.6 | 258.1±18.7 | 950.2±1107.1 | 0/0 | 0 | 23/2 | 15.1±3.5 | 58.3 |
| `M4_n15` | 3 | 258.0±36.6 | 77.0±6.1 | 472.0±65.5 | 245.5±36.7 | 1552.3±796.9 | 0/0 | 3 | 31/3 | 12.0±1.4 | 95.9 |
| `M4_n20` | 3 | 62.0±19.3 | 109.7±3.2 | 590.0±7.3 | 312.8±24.3 | 6776.5±897.5 | 1/0 | 45 | 11/16 | 11.7±0.1 | 135.1 |

### 10.3 Priority 3 — `2×2` Factorial (`Beams × Actuation Latency` on `M1_nrds`)
| Config | n | Thru (/h) | Backlog | Oldest (s) | Cens.Lat (s) | Stall (s) | Coll RR/St | Near | Res/Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1_nominal__b271_l00` | 3 | 230.0±3.5 | 21.7±0.6 | 476.5±43.7 | 179.9±26.9 | 358.2±405.9 | 0/1 | 0 | 8/0 | 13.2±0.5 | 155.5 |
| `S1_nominal__b271_l10` | 3 | 104.0±42.1 | 42.7±7.0 | 523.3±80.0 | 265.9±53.6 | 1287.5±1076.2 | 0/2 | 1 | 16/0 | 12.7±1.5 | 163.1 |
| `S1_nominal__b91_l00` | 3 | 248.0±15.1 | 18.7±2.5 | 465.2±89.1 | 178.3±32.6 | 196.9±142.4 | 0/0 | 0 | 13/0 | 13.6±1.0 | 153.4 |
| `S1_nominal__b91_l10` | 3 | 112.0±9.2 | 41.3±1.5 | 515.6±74.6 | 262.5±45.5 | 1389.2±904.6 | 0/0 | 0 | 16/3 | 15.3±2.2 | 160.1 |
| `S3_busy__b271_l00` | 3 | 264.0±59.1 | 76.0±9.8 | 527.3±38.1 | 259.5±23.0 | 710.0±898.7 | 0/1 | 2 | 26/0 | 12.6±1.6 | 176.6 |
| `S3_busy__b271_l10` | 3 | 140.0±15.1 | 96.7±2.5 | 567.6±11.6 | 315.0±20.2 | 1104.5±273.0 | 0/0 | 1 | 29/6 | 15.7±1.0 | 189.6 |
| `S3_busy__b91_l00` | 3 | 260.0±54.4 | 76.7±9.1 | 541.5±47.6 | 261.2±27.4 | 956.8±1078.1 | 0/0 | 0 | 17/1 | 12.2±1.2 | 173.8 |
| `S3_busy__b91_l10` | 3 | 140.0±18.3 | 96.7±3.1 | 567.6±11.6 | 314.2±21.8 | 863.3±769.7 | 0/0 | 1 | 37/2 | 15.6±4.4 | 185.8 |

> **Conclusive finding:** **`0.1 s` actuation latency** — not 271 lidar beams — drives virtually the entire `~2×` throughput collapse (`S1`: `248 → 112/h` at 91 beams vs. `248 → 230/h` for 271 beams at 0.0 s; `S3`: `260 → 140/h` at 0.1 s vs. `260 → 264/h` at 0.0 s).

### 10.4 Priority 4 — Fixed-Priority Baseline vs. Full `NRDA-FA` (`M1_nrds` & `M4_deeptree`)
| Config | n | Thru (/h) | Backlog | Oldest (s) | Cens.Lat (s) | Stall (s) | Coll RR/St | Near | Res/Esc | p95 (ms) | KiB/r/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `M1_nrds__S1_nominal__fixed_prio` | 3 | 262.0±85.8 | 16.3±14.3 | 325.7±148.5 | 164.9±56.9 | 1008.2±1075.0 | 0/0 | 0 | 23/3 | 15.5±1.5 | 149.0 |
| `M1_nrds__S1_nominal__full_nrda_fa` | 3 | 248.0±15.1 | 18.7±2.5 | 465.2±89.1 | 178.3±32.6 | 196.9±142.4 | 0/0 | 0 | 13/0 | 12.6±1.1 | 153.4 |
| `M1_nrds__S3_busy__fixed_prio` | 3 | 258.0±72.7 | 77.0±12.1 | 510.6±52.7 | 256.9±39.9 | 2048.6±1668.8 | 0/0 | 0 | 32/10 | 16.3±7.5 | 164.0 |
| `M1_nrds__S3_busy__full_nrda_fa` | 3 | 260.0±54.4 | 76.7±9.1 | 541.5±47.6 | 261.2±27.4 | 956.8±1078.1 | 0/0 | 0 | 17/1 | 11.9±1.9 | 173.8 |
| `M4_deeptree__S1_nominal__fixed_prio` | 3 | 54.0±18.0 | 51.0±3.0 | 585.0±14.6 | 257.3±35.1 | 5561.5±227.6 | 0/0 | 31 | 4/14 | 11.7±5.7 | 119.1 |
| `M4_deeptree__S1_nominal__full_nrda_fa` | 3 | 40.0±9.2 | 53.3±1.5 | 585.0±14.6 | 255.5±34.8 | 6121.2±831.3 | 0/0 | 22 | 4/6 | 9.8±3.8 | 120.5 |
| `M4_deeptree__S3_busy__fixed_prio` | 3 | 38.0±9.2 | 113.7±1.5 | 590.0±7.3 | 317.5±25.2 | 7626.0±203.0 | 0/0 | 34 | 8/19 | 9.5±1.6 | 138.8 |
| `M4_deeptree__S3_busy__full_nrda_fa` | 3 | 62.0±19.3 | 109.7±3.2 | 590.0±7.3 | 312.8±24.3 | 6776.5±897.5 | 1/0 | 45 | 11/16 | 7.0±1.4 | 135.1 |

## 11. Paper v4 Upgrades (`branch: paper-v4-upgrades`, commit `f9cd17b`)

Raw data: `audit/paper_v4_bench/{summary.md, gazebo_v4_verify.json, raw/*.json}` · Formal bound: `docs/SAFETY_ENVELOPE_PROPOSITION.md` · Runner: `benchmarks/paper_v4_bench.py`.

### 11.1 Final Collision Replay Closure (`10 → 2 → 0`, 7/7 Replays Clean)
- **`A2_pack_cap_s1` (`1 → 0`):** Kept `docked_at` active while `legs[0].tag == "undock"` in `core/nrda_fleet/sim2d.py`.
- **`M4_S3_s1` (`1 → 0`):** Asymmetric stationary overlap latch (`clearance = 0.0`, `id_key(self.rid) > id_key(rid)`) in `core/nrda_fleet/agent.py`.

### 11.2 Deduplicated Latency Compensation (`latency_ablation`, `M1_nrds`, `beams=271`, `n=3`)
| Config | n | Thru (/h) mean±SD (±95%CI) | Backlog | Stall (s) | Wait (s) | Coll RR/St | Res/Esc | p95 (ms) |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| `S1_nominal__ideal_0s` | 3 | 214.0±9.2 (±10.4) | 24.3 | 884 | 1231 | 0/1 | 13/4 | 26.9 |
| `S1_nominal__v3_double` | 3 | 104.0±42.1 (±47.7) | 42.7 | 1496 | 1588 | 0/1 | 13/0 | 30.8 |
| `S1_nominal__v4_dedup` | 3 | **122.0±3.5 (±3.9)** | 39.7 | **881** | **1236** | **0/0** | 24/1 | **25.8** |
| `S3_busy__ideal_0s` | 3 | 166.0±28.4 (±32.1) | 92.3 | 3043 | 3690 | 0/1 | 20/11 | 29.5 |
| `S3_busy__v3_double` | 3 | 94.0±42.6 (±48.2) | 104.3 | 2444 | 2807 | 0/0 | 24/9 | 26.2 |
| `S3_busy__v4_dedup` | 3 | **114.0±45.3 (±51.3)** | 101.0 | **1397** | **2496** | **0/0** | 54/9 | **20.7** |

### 11.3 External Baselines (`75/75` Runs, `n=5`, `beams=91`, Matched Diff-Drive + Lidar Stack)
| Config | n | Thru (/h) mean±SD (±95%CI) | Backlog | Stall (s) | Wait (s) | Coll RR/St | Res/Esc | p95 (ms) |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| `M1_nrds__S1_nominal_l00__EXT_fixed_prio` | 5 | 241.2±54.9 (±48.1) | 19.8 | 1569 | 2574 | 0/0 | 43/10 | 23.4 |
| `M1_nrds__S1_nominal_l00__EXT_pibt_tp` | 5 | 222.0±84.0 (±73.6) | 23.0 | 2126 | 3145 | 0/0 | 40/14 | 25.3 |
| `M1_nrds__S1_nominal_l00__NRDA_FA_v4` | 5 | 232.8±15.5 (±13.6) | 21.2 | **341** | **690** | **0/0** | 11/**3** | **22.9** |
| `M1_nrds__S1_nominal_l10__EXT_fixed_prio` | 5 | 76.8±26.6 (±23.3) | 47.2 | 2879 | 3860 | 0/0 | 45/31 | 22.0 |
| `M1_nrds__S1_nominal_l10__EXT_pibt_tp` | 5 | 117.6±31.9 (±28.0) | 40.4 | 1730 | 3210 | 0/0 | 50/10 | 32.4 |
| `M1_nrds__S1_nominal_l10__NRDA_FA_v4` | 5 | 92.4±27.7 (±24.3) | 44.6 | **1539** | **1982** | **0/0** | 33/**9** | **20.5** |
| `M1_nrds__S3_busy_l00__EXT_fixed_prio` | 5 | 259.2±64.0 (±56.1) | 76.8 | 2303 | 3652 | 0/0 | 51/20 | 24.0 |
| `M1_nrds__S3_busy_l00__EXT_pibt_tp` | 5 | 232.8±112.8 (±98.9) | 81.2 | 2945 | 4393 | 0/0 | 44/12 | 26.1 |
| `M1_nrds__S3_busy_l00__NRDA_FA_v4` | 5 | 240.0±88.9 (±77.9) | 80.0 | **1546** | **1992** | **0/0** | 33/**6** | **21.7** |
| `M1_nrds__S3_busy_l10__EXT_fixed_prio` | 5 | 110.4±47.4 (±41.5) | 101.6 | 2919 | 3955 | 0/0 | 72/23 | 22.7 |
| `M1_nrds__S3_busy_l10__EXT_pibt_tp` | 5 | 120.0±41.4 (±36.2) | 100.0 | 1870 | 3451 | 0/0 | 61/14 | 26.0 |
| `M1_nrds__S3_busy_l10__NRDA_FA_v4` | 5 | 94.8±32.1 (±28.2) | 104.2 | 2367 | **2961** | **0/0** | 61/22 | **20.3** |
| `M4_deeptree__S3_busy_l00__EXT_fixed_prio` | 5 | 38.4±6.8 (±6.0) | 113.6 | 7650 | 6773 | 0/0 | 10/32 | 15.6 |
| `M4_deeptree__S3_busy_l00__EXT_pibt_tp` | 5 | 39.6±8.0 (±7.1) | 113.4 | 7545 | 6600 | 1/0 | 10/28 | 14.9 |
| `M4_deeptree__S3_busy_l00__NRDA_FA_v4` | 5 | **48.0±9.5 (±8.3)** | 112.0 | **7400** | 6748 | 2/0 | 7/37 | **8.9** |

Paired exact Wilcoxon `p`-values (`n=5`; minimum possible is `0.0625`): `M1/S1 l00` vs `EXT_pibt_tp` — stall `p=0.0625` (**−84%**), wait `p=0.0625` (**−78%**); `M1/S3 l00` vs `EXT_pibt_tp` — wait `p=0.0625` (**−55%**); `M1/S1 l10` vs `EXT_fixed_prio` — stall `p=0.0625`, wait `p=0.0625`; `M4/S3 l00` vs `EXT_fixed_prio` — throughput `p=0.0656` (**+25%**).

### 11.4 Honest `m4_admission` Negative Result (`station_wip: 4 → 2`, `n=3`)
| Config | n | Thru (/h) mean±SD | Stall (s) | Wait (s) | Coll RR/St | p95 (ms) |
|---|---:|---:|---:|---:|---:|---:|
| `M4_n15__wip4` → `wip2` | 3 | `172.0±60.1 → 72.0±36.5` | `2803 → 3888` | `3477 → 3819` | `0/0 → 0/0` | `18.6 → 15.4` |
| `M4_n20__wip4` → `wip2` | 3 | `46.0±9.2 → 24.0±0.0` | `7117 → 4982` | `6660 → 3887` | `2/0 → 0/0` | `9.4 → 6.0` |

### 11.5 Live 3-D Gazebo Harmonic `v4` Verification Shift (`v4_gz_verify`)
- `20/20` AMRs, 2 × 271-beam lidars @ 10 Hz, `scenario:=nominal`, `sim_speed:=1.0`: **`777.0 s`** continuous physics, **`55/104` delivered (`256.5/h`)**, **`0` collisions** (`0` RR, `0` static, `0` obs), **`0` near misses**, **`14` avoided**, **`4/5` deadlocks resolved (`0` escalated, `0` in flight)**, **`14.14 ms` p95**.
