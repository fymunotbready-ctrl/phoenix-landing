# Talk track (10 minutes)

1. Problem: land a vehicle on a 2–3.5 m pad when sensors are noisy.
2. Plant: point mass, gravity, gimbaled thrust, rocket-equation fuel.
3. Phase 0: free-fall time must match sqrt(2h/g). If this fails, nothing else matters.
4. Control: sink-rate law + lateral PD. Not a neural net.
5. Nav: IMU + baro + GNSS fused; vision updates x when the pad is seen.
6. Safety: dirty pad → ABORT. That is a rule, not an LLM.
7. Proof: `make test` and `make eval` (100 trials).
8. Limits: 2D sim, classical vision, hand-tuned gains. Next: 3D, real camera, learned detector.
