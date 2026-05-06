# Thesis Statistical Support

## Controller Summary

| controller | n | recovered | recovery rate | 95% CI | max recovered impulse | mean roll | mean yaw | energy proxy |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| always_asymmetric | 45360 | 28262 | 0.623 | [0.619, 0.628] | 7.028 | 0.280 | 0.225 | 2.630 |
| conditional | 45360 | 27234 | 0.600 | [0.596, 0.605] | 6.852 | 0.297 | 0.165 | 2.210 |
| symmetric | 45360 | 21581 | 0.476 | [0.471, 0.480] | 6.000 | 0.359 | 0.145 | 1.900 |

## Pairwise Recovery-Rate Tests

| contrast | difference | z | p |
|---|---:|---:|---:|
| conditional - symmetric | 0.125 | 37.65 | 0.000e+00 |
| always_asymmetric - symmetric | 0.147 | 44.58 | 0.000e+00 |
| always_asymmetric - conditional | 0.023 | 7.00 | 2.502e-12 |
