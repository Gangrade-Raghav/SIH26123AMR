# Paper v4 Upgrade Benchmark Summary (n=10 Matched Seeds, 95% CIs)

## Suite: `latency_ablation`

| Config | n | Thru (/h) mean±SD (±95%CI) | Backlog | Stall (s) | Wait (s) | Coll RR/St | Res/Esc | p95 (ms) |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| `S1_nominal__ideal_0s` | 3 | 214.0±9.2 (±10.4) | 24.3 | 884 | 1231 | 0/1 | 13/4 | 26.9 |
| `S1_nominal__v3_double` | 3 | 104.0±42.1 (±47.7) | 42.7 | 1496 | 1588 | 0/1 | 13/0 | 30.8 |
| `S1_nominal__v4_dedup` | 3 | 122.0±3.5 (±3.9) | 39.7 | 881 | 1236 | 0/0 | 24/1 | 25.8 |
| `S3_busy__ideal_0s` | 3 | 166.0±28.4 (±32.1) | 92.3 | 3043 | 3690 | 0/1 | 20/11 | 29.5 |
| `S3_busy__v3_double` | 3 | 94.0±42.6 (±48.2) | 104.3 | 2444 | 2807 | 0/0 | 24/9 | 26.2 |
| `S3_busy__v4_dedup` | 3 | 114.0±45.3 (±51.3) | 101.0 | 1397 | 2496 | 0/0 | 54/9 | 20.7 |

## Suite: `external_baselines`

| Config | n | Thru (/h) mean±SD (±95%CI) | Backlog | Stall (s) | Wait (s) | Coll RR/St | Res/Esc | p95 (ms) |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| `M1_nrds__S1_nominal_l00__EXT_fixed_prio` | 5 | 241.2±54.9 (±48.1) | 19.8 | 1569 | 2574 | 0/0 | 43/10 | 23.4 |
| `M1_nrds__S1_nominal_l00__EXT_pibt_tp` | 5 | 222.0±84.0 (±73.6) | 23.0 | 2126 | 3145 | 0/0 | 40/14 | 25.3 |
| `M1_nrds__S1_nominal_l00__NRDA_FA_v4` | 5 | 232.8±15.5 (±13.6) | 21.2 | 341 | 690 | 0/0 | 11/3 | 22.9 |
| `M1_nrds__S1_nominal_l10__EXT_fixed_prio` | 5 | 76.8±26.6 (±23.3) | 47.2 | 2879 | 3860 | 0/0 | 45/31 | 22.0 |
| `M1_nrds__S1_nominal_l10__EXT_pibt_tp` | 5 | 117.6±31.9 (±28.0) | 40.4 | 1730 | 3210 | 0/0 | 50/10 | 32.4 |
| `M1_nrds__S1_nominal_l10__NRDA_FA_v4` | 5 | 92.4±27.7 (±24.3) | 44.6 | 1539 | 1982 | 0/0 | 33/9 | 20.5 |
| `M1_nrds__S3_busy_l00__EXT_fixed_prio` | 5 | 259.2±64.0 (±56.1) | 76.8 | 2303 | 3652 | 0/0 | 51/20 | 24.0 |
| `M1_nrds__S3_busy_l00__EXT_pibt_tp` | 5 | 232.8±112.8 (±98.9) | 81.2 | 2945 | 4393 | 0/0 | 44/12 | 26.1 |
| `M1_nrds__S3_busy_l00__NRDA_FA_v4` | 5 | 240.0±88.9 (±77.9) | 80.0 | 1546 | 1992 | 0/0 | 33/6 | 21.7 |
| `M1_nrds__S3_busy_l10__EXT_fixed_prio` | 5 | 110.4±47.4 (±41.5) | 101.6 | 2919 | 3955 | 0/0 | 72/23 | 22.7 |
| `M1_nrds__S3_busy_l10__EXT_pibt_tp` | 5 | 120.0±41.4 (±36.2) | 100.0 | 1870 | 3451 | 0/0 | 61/14 | 26.0 |
| `M1_nrds__S3_busy_l10__NRDA_FA_v4` | 5 | 94.8±32.1 (±28.2) | 104.2 | 2367 | 2961 | 0/0 | 61/22 | 20.3 |
| `M4_deeptree__S3_busy_l00__EXT_fixed_prio` | 5 | 38.4±6.8 (±6.0) | 113.6 | 7650 | 6773 | 0/0 | 10/32 | 15.6 |
| `M4_deeptree__S3_busy_l00__EXT_pibt_tp` | 5 | 39.6±8.0 (±7.1) | 113.4 | 7545 | 6600 | 1/0 | 10/28 | 14.9 |
| `M4_deeptree__S3_busy_l00__NRDA_FA_v4` | 5 | 48.0±9.5 (±8.3) | 112.0 | 7400 | 6748 | 2/0 | 7/37 | 8.9 |

## Suite: `m4_admission`

| Config | n | Thru (/h) mean±SD (±95%CI) | Backlog | Stall (s) | Wait (s) | Coll RR/St | Res/Esc | p95 (ms) |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| `M4_n15__wip2` | 3 | 72.0±36.5 (±41.3) | 108.0 | 3888 | 3819 | 0/0 | 4/17 | 15.4 |
| `M4_n15__wip4` | 3 | 172.0±60.1 (±68.0) | 91.3 | 2803 | 3477 | 0/0 | 21/10 | 18.6 |
| `M4_n20__wip2` | 3 | 24.0±0.0 (±0.0) | 116.0 | 4982 | 3887 | 0/0 | 2/16 | 6.0 |
| `M4_n20__wip4` | 3 | 46.0±9.2 (±10.4) | 112.3 | 7117 | 6660 | 2/0 | 4/19 | 9.4 |

## Paired Statistical Comparisons (Wilcoxon / approx.*)

| Suite | A | B | Thru p | Stall p | Wait p |
|---|---|---|---|---|---|
| `latency_ablation` | `S1_nominal__v3_double` | `S1_nominal__v4_dedup` | 0.7500 | 1.0000 | 1.0000 |
| `latency_ablation` | `S3_busy__v3_double` | `S3_busy__v4_dedup` | 0.7500 | 0.5000 | 0.5000 |
| `external_baselines` | `M1_nrds__S1_nominal_l00__EXT_pibt_tp` | `M1_nrds__S1_nominal_l00__NRDA_FA_v4` | 0.6250 | 0.0625 | 0.0625 |
| `external_baselines` | `M1_nrds__S3_busy_l00__EXT_pibt_tp` | `M1_nrds__S3_busy_l00__NRDA_FA_v4` | 1.0000 | 0.1875 | 0.0625 |
| `external_baselines` | `M1_nrds__S1_nominal_l10__EXT_fixed_prio` | `M1_nrds__S1_nominal_l10__NRDA_FA_v4` | 0.1875 | 0.0625 | 0.0625 |
| `external_baselines` | `M1_nrds__S3_busy_l10__EXT_fixed_prio` | `M1_nrds__S3_busy_l10__NRDA_FA_v4` | 0.8125 | 0.4375 | 0.1250 |
| `external_baselines` | `M4_deeptree__S3_busy_l00__EXT_fixed_prio` | `M4_deeptree__S3_busy_l00__NRDA_FA_v4` | 0.0656 | 0.6250 | 0.6250 |
| `m4_admission` | `M4_n20__wip4` | `M4_n20__wip2` | 0.2500 | 0.2500 | 0.2500 |

