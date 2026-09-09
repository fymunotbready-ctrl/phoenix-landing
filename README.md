# PHOENIX

C++17 closed-loop **precision landing simulation**.

Not flight software. Not a neural net. A plant → sensors → estimator →
vision → control → safety → 100-trial eval stack.

[![test](https://github.com/YOURUSER/phoenix-landing/actions/workflows/ci.yml/badge.svg)](https://github.com/YOURUSER/phoenix-landing/actions)

```bash
make test
make eval
make demo    # also writes artifacts/traj.svg
```

## Results

| Gate | Result |
|---|---|
| Phase 0 free-fall vs sqrt(2h/g) | PASS |
| Phase 1 PID hover | PASS |
| Phase 2 landing | PASS |
| Phase 3 noisy nav | PASS |
| Phase 4 classical vision | PASS |
| Phase 5 unsafe-pad abort | PASS |
| Phase 6 100 trials | 40/40 nominal · 20/20 wind · 20/20 engine-out · 20/20 abort |

Landing pass rule: grounded, |vz| ≤ 2.5 m/s, |x| ≤ 3.5 m.

## Tonight

See `docs/TONIGHT.md`. Short version: `make test`, then push to a public repo.

## What this is

Autonomy / GNC practice in C++. The camera path is threshold + centroid, not deep learning.

## Interview

`docs/INTERVIEW.md`
