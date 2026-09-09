# PHOENIX evaluation

Closed-loop C++ trials. Sensors + vision. Safety enabled on unsafe-pad cases.

| Case | Pass | n | Rule |
|---|---|---|---|
| nominal | 40 | 40 | grounded, \|vz\| ≤ 2.5 m/s, \|x\| ≤ 3.5 m |
| wind | 20 | 20 | same |
| engine_out | 20 | 20 | grounded, \|vz\| < 4 m/s |
| unsafe_pad | 20 | 20 | supervisor aborts |

False aborts on landing cases: 0

Re-run: `make eval`
