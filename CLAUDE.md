# CLAUDE.md: conventions for Apex (full car CAD + 1:10 RC prototype)

1. **Every change ships with a Verify command** (a `make` target or `pytest` selection) in its PR description.
2. **Analytic before numeric.** Every physics model (kinematics, tyre, dynamics, FEA, motor/thermal) has an
   analytic or published reference test in `tests/` before anything relies on it. Tolerances are stated in
   the test and never loosened silently.
3. **`spec/car.yaml` and `spec/rc.yaml` are the single source of truth.** No magic numbers in CAD, sim,
   ECAD checks or firmware config; firmware parameters are generated from the spec.
4. **Units, frames, signs and corner order follow ADR 0001.** Changing one is a new ADR.
5. **Nothing is measured yet.** Results are modelled; datasheet numbers cite their source.
6. **CAD quality bar:** pairwise clash check, contact graph (no floating parts), swept clearance at full
   steering x full suspension travel, valid solids, spline surfaces, no placeholder boxes; look at renders.
7. Firmware: C++17 core with no Arduino/ESP-IDF includes, warning-free with `-Wall -Wextra -Werror`,
   ASan + UBSan host tests; HAL in the sketch only.
8. Deterministic: seeded RNG only. Fixtures are committed; regenerating one is a reviewed change.
9. Hard-to-reverse decisions get an ADR in `docs/adr/` (immutable once Accepted; supersede with a new one).
10. Never commit to `main` once the GitHub repo exists; one logical change per PR; red CI never merges;
    commit messages explain why.
