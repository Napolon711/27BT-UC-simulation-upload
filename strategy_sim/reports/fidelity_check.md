# Population fidelity check

Generated on WEILAI. Policy = deterministic act() over each run's val split; Human = logged actions on the same split.

| variant | algo | best step | n val | fire (pol/hum) | nav_mag (pol/hum) | named (pol/hum) |
|---|---|---|---|---|---|---|
| bc_avg | bc | 14000 | 99570 | 0.084 / 0.161 | 0.223 / 0.271 | 0.491 / 0.512 |
| bc_aggro | bc | 3000 | 25870 | 0.182 / 0.262 | 0.257 / 0.268 | 0.552 / 0.543 |
| bc_winner | bc | 8000 | 49576 | 0.101 / 0.171 | 0.275 / 0.285 | 0.494 / 0.515 |
| iql_avg | iql | 19000 | 99570 | 0.104 / 0.161 | 0.221 / 0.271 | 0.497 / 0.512 |

## Variant separation (|diff| on policy fire/nav/named)

- bc_avg vs bc_aggro: fire 0.098, nav 0.034, named 0.061
- bc_avg vs bc_winner: fire 0.017, nav 0.052, named 0.002
- bc_avg vs iql_avg: fire 0.020, nav 0.002, named 0.006
- bc_aggro vs bc_winner: fire 0.081, nav 0.018, named 0.059
- bc_aggro vs iql_avg: fire 0.078, nav 0.036, named 0.055
- bc_winner vs iql_avg: fire 0.003, nav 0.054, named 0.003
