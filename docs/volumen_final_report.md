# Volumen — Final Project Report
*Dataset 20260414_sve. Date 2026-04-21.*

## Headline results
- runs_5 empty (24-scan, n=10): mean **209.936 mL**, std 0.116
- runs_6_paper (1 paper, n=3): Δ = -0.406 mL, Cohen d = 3.11
- runs_7_doublepaper (2 papers, n=3): Δ = -0.843 mL, Cohen d = 9.83
- runs_8 24-scan empty (n=3): mean 210.769 mL
- runs_8 8-scan empty (n=2): mean 206.892 mL
- Scan-count effect: 24 ↔ 8 scans drops reported volume by ~4 mL (wall coverage, not filters)

## Per-run volumes

### runs_5 (24-scan empty)
- run1: 209.6747 mL
- run2: 209.8345 mL
- run3: 209.9387 mL
- run4: 210.0925 mL
- run5: 210.0678 mL
- run6: 210.0251 mL
- run7: 209.9702 mL
- run8: 209.8744 mL
- run9: 209.9578 mL
- run10: 209.9291 mL

### runs_6_paper (1 paper)
- run1: 209.3655 mL
- run2: 209.7151 mL
- run3: 209.5116 mL

### runs_7_doublepaper (2 papers)
- run1: 209.1290 mL
- run2: 209.0444 mL
- run3: 209.1081 mL

### runs_8_vertical_cam
| run | label | scans | n_pts | V (mL) |
|---|---|---:|---:|---:|
| run_1 | 24-scan empty | 24 | 237,828 | 211.262 |
| run_2 | 24-scan empty | 24 | 238,272 | 210.290 |
| run_3 | 24-scan empty | 24 | 233,930 | 210.754 |
| run_4 | 18-scan empty | 18 | 186,579 | 211.211 |
| run_5 | 8-scan empty | 8 | 76,496 | 207.002 |
| run_6 | 8-scan empty | 8 | 76,599 | 206.782 |
| run_7_1paper | 8-scan 1 paper | 8 | 75,833 | 206.179 |
| run_8_1paper | 8-scan 1 paper | 8 | 76,215 | 206.449 |
| run_9_2papers | 8-scan 2 papers | 8 | 76,095 | 205.971 |
| run_10_2papers | 10-scan 2 papers | 10 | 94,659 | 205.989 |
| run_11_1paper | 10-scan 1 paper | 10 | 94,343 | 206.094 |

Data CSV: `results/all_runs_20260421.csv`
PDF report: `docs/volumen_final_report.pdf`
