# Relatório Estatístico — Experimentos 1, 2 e 3

Backend estatístico: `scipy.stats`

## Tabela 2 — Ablação 11v11
| Métrica Tática | V1 (Baseline) | V2 (BT+Util.) | V2B (+Shielding) | V3 (Completa) |
| :--- | :---: | :---: | :---: | :---: |
| Passes Completados (%) | 13.13 ± 9.78 | 19.55 ± 13.06 | 29.21 ± 11.00 | 23.29 ± 6.93 |
| Passes Completados / min | 0.66 ± 0.54 | 1.10 ± 0.64 | 1.86 ± 0.75 | 2.36 ± 0.70* |
| Chutes em Janela Aberta (%) | 0.00 ± 0.00 | 5.00 ± 15.81 | 39.62 ± 47.30 | 65.83 ± 28.69* |
| Tempo Médio de Retenção (s) | 1.39 ± 0.52 | 1.64 ± 0.70 | 1.59 ± 0.52 | 1.62 ± 0.32 |
| Posse de Bola (%) | 36.66 ± 14.04 | 42.93 ± 16.27 | 47.40 ± 6.54 | 53.59 ± 5.64* |
| Gols Marcados | 0.00 ± 0.00 | 0.00 ± 0.00 | 0.50 ± 0.71 | 0.70 ± 0.95 |
| Gols Sofridos | 0.30 ± 0.48 | 0.40 ± 0.70 | 0.20 ± 0.42 | 0.00 ± 0.00 |
| Colisões e Invasões de Área | 406.30 ± 83.13 | 392.20 ± 77.00 | 388.60 ± 23.72 | 391.60 ± 28.98 |

### Testes Não-Paramétricos (Kruskal-Wallis + Mann-Whitney Holm-Bonferroni)
- **Passes Completados (%)**: Kruskal H=9.012 (p=0.0291) | V1_vs_V2: p=0.6135, V2_vs_V2B: p=0.3633, V2B_vs_V3: p=0.6135, V1_vs_V3: p=0.1806
- **Passes Completados / min**: Kruskal H=20.875 (p=0.0001) | V1_vs_V2: p=0.3108, V2_vs_V2B: p=0.3108, V2B_vs_V3: p=0.3108, V1_vs_V3: p=0.0010
- **Chutes em Janela Aberta (%)**: Kruskal H=25.308 (p=0.0000) | V1_vs_V2: p=0.3887, V2_vs_V2B: p=0.0310, V2B_vs_V3: p=0.3887, V1_vs_V3: p=0.0003
- **Tempo Médio de Retenção (s)**: Kruskal H=1.740 (p=0.6281) | V1_vs_V2: p=1.0000, V2_vs_V2B: p=1.0000, V2B_vs_V3: p=1.0000, V1_vs_V3: p=0.6479
- **Posse de Bola (%)**: Kruskal H=13.175 (p=0.0043) | V1_vs_V2: p=0.3847, V2_vs_V2B: p=0.3239, V2B_vs_V3: p=0.1617, V1_vs_V3: p=0.0068
- **Gols Marcados**: Kruskal H=11.471 (p=0.0094) | V1_vs_V2: p=1.0000, V2_vs_V2B: p=0.1033, V2B_vs_V3: p=1.0000, V1_vs_V3: p=0.0571
- **Gols Sofridos**: Kruskal H=3.711 (p=0.2944) | V1_vs_V2: p=1.0000, V2_vs_V2B: p=1.0000, V2B_vs_V3: p=0.5025, V1_vs_V3: p=0.3069
- **Colisões e Invasões de Área**: Kruskal H=0.496 (p=0.9198) | V1_vs_V2: p=1.0000, V2_vs_V2B: p=1.0000, V2B_vs_V3: p=1.0000, V1_vs_V3: p=1.0000

### Totais Absolutos por Variante (Experimento 1)
| Variante | Runs | Passes (Certos/Tent.) | Chutes (Abertos/Total) | Gols (Pró/Contra) | Colisões | Invasões |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| V1 | 10 | 33/261 | 0/0 | 0/3 | 4044 | 19 |
| V2 | 10 | 55/252 | 1/2 | 0/4 | 3905 | 17 |
| V2B | 10 | 93/357 | 14/130 | 5/2 | 3864 | 22 |
| V3 | 10 | 118/566 | 28/52 | 7/0 | 3863 | 53 |

## Tabela 3 — Maestro & Free-Space
| Métrica (Experimento 2) | Padrão (ON) | Ablacionado (OFF) | $p$-valor | $r$ (Effect) |
| :--- | :---: | :---: | :---: | :---: |
| Taxa de Troca de Papéis (switches/s) | 2.008 ± 0.329 | 5.860 ± 1.047 | 0.0002 | -1.000 |
| Distância ao Marcador Mais Próximo (m) | 0.57 ± 0.12 | 0.46 ± 0.12 | 0.0376 | 0.560 |
| Frames com Passe Aberto (%) | 57.50 ± 14.73 | 60.14 ± 11.48 | 0.7337 | -0.100 |

## Tabela 4 — Orçamento 60 Hz
| Módulo do Pipeline | Média ± DP (ms) | Mediana [IQR] (ms) | p95 / Máx (ms) | Violações > 16,67 ms (%) |
| :--- | :---: | :---: | :---: | :---: |
| WorldModel | 0.664 ± 0.244 | 0.622 [0.303] | 1.132 / 5.127 | 0.00 |
| Maestro | 0.055 ± 0.025 | 0.050 [0.016] | 0.075 / 1.446 | 0.00 |
| BT + Utilidade | 7.173 ± 2.336 | 6.881 [2.214] | 10.776 / 13.076 | 0.00 |
| C-VG + Trapezoidal (por robô) | 1.094 ± 1.136 | 0.773 [1.346] | 3.304 / 11.032 | 0.00 |
| C-VG + Trapezoidal (equipe) | 2.424 ± 2.524 | 1.614 [1.999] | 6.658 / 37.401 | 0.31 |
| Comunicação | 0.299 ± 0.119 | 0.256 [0.158] | 0.525 / 2.650 | 0.00 |
| Total do Ciclo | 10.616 ± 3.617 | 9.862 [4.149] | 17.172 / 41.008 | 5.93 |
