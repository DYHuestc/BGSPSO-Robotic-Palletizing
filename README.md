# BGSPSO robotic palletizing optimization

MATLAB R2021 or later. All optimizer entry points use the interface
`[f,x,curve] = algorithm(N,T,lb,ub,D,fobj)`, for bounded minimization.

## Files and execution

- `BGSPSO.m`, `PSO.m`: proposed and standard optimizers.
- `DSPSO.m`, `MDEDPSO.m`, `MSMLPSO.m`, `ADMPSO.m`, `MShOA.m`: independent implementations of the published mathematical search mechanisms, under a common fixed-iteration interface. These are not author-distributed source files. MSMLPSO is the project entry point for the published MPLPSO method.
- `HLO.m`: author-distributed HLO version 1.0, with row-vector bound normalization and validation. Author attribution and numerical update laws are retained.
- `generate_pallet_environment.m`, `run_palletizing.m`, `replot_pallet_saved.m`: environment, experiment, trajectory verification, statistics and visualization.
- `Maps/`: archived environment and machine-readable configuration.
- `smoke_test.m`: basic interface tests for all eight optimizers and map-reference verification.

All eight optimizer entry points are included. Use a population size divisible by three (at least six) for MSMLPSO. The default experiment uses 30 agents, 150 iterations and 30 independent runs for each method. Objective-call counts and wall-clock times are logged as computational-cost diagnostics; the stopping condition is the fixed number of iterations, not an equal evaluation budget.

```matlab
clear functions; rehash;
smoke_test
run_palletizing([],30,30,150)
```

## Algorithm references and implementation choices

- DSPSO: https://doi.org/10.1007/s10586-025-05201-7 . Binary GA over consecutive global bests, population 3, min(10,D) generations. GA uses binary tournament selection, one-point crossover probability 0.8, and bit-flip probability 1/D. PSO inertia 0.9 to 0.4, c1=c2=2, velocity cap 0.2 times variable range. GA selection details and the fixed-iteration interface are implementation choices requiring comparison to author code.
- MDE-DPSO: https://doi.org/10.1038/s41598-024-82648-5 . Cosine inertia, sine/cosine learning factors, center-nearest particle, perturbation, two DE mutation strategies and archive. F=0.5, top fraction 0.2, archive capacity 100, stagnation threshold 10, c3=0.1. CR=0.9, zero initial velocity, per-particle stagnation tracking and archive initialization are implementation choices. The original stopping rule is evaluation-based; this implementation uses the requested outer iterations.
- MPLPSO: https://doi.org/10.3390/a19060474 . Three-member groups, type-specific pools, elite and central learning, worst-particle replacement and hierarchical reclassification. Requires N divisible by 3 and N>=6. Tc=5, linear inertia 0.9 to 0.4 and velocity cap 0.2 times variable range are implementation choices. c1=c2=c3=2.
- MShOA: https://doi.org/10.3390/math13091500 . Polarization type and angle classification, foraging, attack and defense/shelter. Normalized dot product for real-valued angle computation; random sign in defense/shelter, k uniform on [0,0.3].
- ADMPSO: https://doi.org/10.1016/j.asoc.2026.115525 . Section 3, Eqs. (4)–(33), Algorithm 1. Latin hypercube sampling; pairwise spatial and fitness diversity (alpha=0.5, beta=0.6); nonlinear inertia and learning factors; ratio thresholds 0.3 and 0.7; stagnation feedback; rank-weighted sampling; phase-specific guided jumps or LHS reconstruction, elite crossover and Gaussian mutation; cosine-controlled neighborhood direction; elite protection, greedy acceptance, and five-candidate global refinement. Inconsistencies and unspecified details are resolved as follows: Algorithm 1 and Fig. 1 set the early jump probability to 0.4 (prose states 0.6); Eq. (22) is applied in ascending fitness order to prioritize worse particles as intended; rank-nearest neighbors form up to three pairs; special moves serve as anchors for standard PSO updates as shown in Algorithm 1; initial velocity is zero; Eq. (32) uses uniform perturbations and Algorithm 1 applies refinement at each iteration; improved global refinement is inserted into the best population member. Zero denominators and nonpositive fitness maxima are handled numerically. Bounds are clipped. These choices are explicitly reproducible but not verified against author source.
- HLO: https://doi.org/10.1109/ACCESS.2026.3735902 . User-supplied author source v1.0, with author attribution preserved. The projectile, prey prediction, rank-based confidence, perturbation, step-size and greedy replacement equations are unchanged.

The archived map has 11 random obstacles and 2 fixed facilities, seed 20261027. The results of this experiment must be generated from the exact source and map configuration used for the reported figures and tables. MATLAB execution has not been verified in the preparation environment. This package contains all eight executable entry-point source files; the five independently written comparison methods have not been validated against author-distributed implementations. The manuscript must report the actual implementations and parameters, and all result tables and figures must be regenerated with these sources. This is the robotic palletizing experiment package; CEC2022 benchmark functions and benchmark raw results are not included. Check the redistribution terms of the author-provided HLO source before publicly posting it.

## Running and checking results

```matlab
% Quick optimizer and archived-map checks
smoke_test
% Small end-to-end test (exploratory only)
run_palletizing([],1,6,3)
% Full robotic trajectory experiment
run_palletizing([],30,30,150)
% Generate figures from the most recent saved experiment
replot_pallet_saved
```

`run_palletizing` records all 30 results, seeds, population sizes, evaluation counts, timing, trajectories and independently verified feasibility in CSV and MAT outputs. Figures are exported as PNG (600 dpi), FIG and PDF (vector where supported). The optional MATLAB Statistics and Machine Learning Toolbox supplies signed-rank p-values; the base MATLAB implementation also reports paired sign-test and Friedman statistics. The archived map and machine-readable configuration are in `Maps/`.
