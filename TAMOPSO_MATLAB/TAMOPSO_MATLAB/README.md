# TAMOPSO MATLAB implementation

This folder contains a modular, self-contained MATLAB implementation of a multi-objective particle swarm optimizer using the main TAMOPSO mechanisms:

- simplex-lattice reference vectors and a composite particle priority score;
- three task groups with a 1:3:1 population split;
- archive-guided PSO search and adaptive Lévy/normal mutation;
- a bounded non-dominated archive with grid-density and local-uniformity pruning;
- personal-best updates based first on Pareto dominance and then on distance to the normalized zero point.

## Files

- `TAMOPSO.m` — optimizer and its helper routines.
- `demo_TAMOPSO.m` — runnable ZDT1 example.

## Run the example

Place both files in the MATLAB current folder, then run:

```matlab
demo_TAMOPSO
```

## Use the optimizer

```matlab
objFun = @(x) [sum(x.^2), sum((x - 1).^2)];
nVar = 10;
lb = -ones(1, nVar);
ub =  ones(1, nVar);

options.SwarmSize = 100;
options.MaxIt = 250;
options.ArchiveSize = 150;

[archive, history, state] = TAMOPSO(objFun, nVar, lb, ub, options);
```

All objective functions are treated as minimization objectives. The objective function must accept one decision vector and return one finite numeric vector containing at least two objective values.

`archive.Position` stores the non-dominated decision vectors; `archive.Cost` stores the corresponding objective vectors. The optional `history` output records archive size, the adaptive mutation threshold, the diversity/convergence weighting factor, group sizes, and archive objective summaries. `state` contains the final swarm and personal-best information.

