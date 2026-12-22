
# TAMOPSO

[![Journal](https://img.shields.io/badge/Journal-Scientific%20Reports-blue)](https://www.nature.com/articles/s41598-026-42372-8)
[![Year](https://img.shields.io/badge/Year-2026-green)](https://doi.org/10.1038/s41598-026-42372-8)
[![Language](https://img.shields.io/badge/Language-MATLAB-orange)](https://www.mathworks.com/products/matlab.html)
[![Research](https://img.shields.io/badge/Research-UAV%20Path%20Optimization-purple)](https://www.nature.com/articles/s41598-026-42372-8)

[![Algorithm](https://img.shields.io/badge/Algorithm-TAMOPSO-red)](https://www.nature.com/articles/s41598-026-42372-8)
[![Optimization](https://img.shields.io/badge/Optimization-Multi--Objective-blue)](https://www.nature.com/articles/s41598-026-42372-8)
[![Dimension](https://img.shields.io/badge/Environment-3D%20Optimization-purple)](https://www.nature.com/articles/s41598-026-42372-8)
[![PSO](https://img.shields.io/badge/Method-Particle%20Swarm%20Optimization-orange)](https://www.nature.com/articles/s41598-026-42372-8)
[![Task Allocation](https://img.shields.io/badge/Method-Dynamic%20Task%20Allocation-green)](https://www.nature.com/articles/s41598-026-42372-8)
[![Mutation](https://img.shields.io/badge/Mutation-Adaptive%20L%C3%A9vy%20Flight-yellow)](https://www.nature.com/articles/s41598-026-42372-8)
[![Pareto](https://img.shields.io/badge/Archive-Pareto%20Optimization-blueviolet)](https://www.nature.com/articles/s41598-026-42372-8)
[![UCI](https://img.shields.io/badge/Metric-Uniform%20Contribution%20Index-teal)](https://www.nature.com/articles/s41598-026-42372-8)
[![Application](https://img.shields.io/badge/Application-UAV%20Navigation-success)](https://www.nature.com/articles/s41598-026-42372-8)
[![Path Planning](https://img.shields.io/badge/Task-3D%20Path%20Planning-blue)](https://www.nature.com/articles/s41598-026-42372-8)
[![Collision Avoidance](https://img.shields.io/badge/Feature-Obstacle%20Avoidance-critical)](https://www.nature.com/articles/s41598-026-42372-8)
[![Terrain](https://img.shields.io/badge/Simulation-3D%20Terrain-orange)](https://www.nature.com/articles/s41598-026-42372-8)
[![Benchmark](https://img.shields.io/badge/Benchmark-14%20Algorithms-informational)](https://www.nature.com/articles/s41598-026-42372-8)
[![Simulation](https://img.shields.io/badge/Scenarios-7%20Peak%20%7C%2010%20Peak-green)](https://www.nature.com/articles/s41598-026-42372-8)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2024b-orange)](https://www.mathworks.com/products/matlab.html)
[![Platform](https://img.shields.io/badge/Platform-Windows%2011-blue)](https://www.microsoft.com/windows)
[![Source Code](https://img.shields.io/badge/Source%20Code-GitHub-black?logo=github)](https://github.com/farhoudrasoulie/TAMOPSO)
[![DOI](https://img.shields.io/badge/DOI-10.1038%2Fs41598--026--42372--8-blue)](https://doi.org/10.1038/s41598-026-42372-8)
[![Open Access](https://img.shields.io/badge/Article-Open%20Access-brightgreen)](https://www.nature.com/articles/s41598-026-42372-8)
[![License](https://img.shields.io/badge/Article%20License-CC%20BY--NC--ND%204.0-lightgrey)](https://creativecommons.org/licenses/by-nc-nd/4.0/)




<img width="720" height="360" alt="SpxP" src="https://github.com/user-attachments/assets/fbc0ed59-dfe0-47e4-90a9-b5392f5b3454" />

# 3D UAV Flight-Path Planning Using Task-Allocation &amp; Archive-Guided Mutation PSO (TAMOPSO)


<img width="7800" height="3200" alt="Abstract" src="https://github.com/user-attachments/assets/f423b597-02ff-472e-b0db-01ec6713b52c" />


**3D UAV Path Optimization Using a Task-Allocation and Archive-Guided Mutation Particle Swarm Optimization Algorithm:**
Three-dimensional flight-path planning for unmanned aerial vehicles (UAVs) inherently involves multiple, often conflicting objectives—minimizing route length and energy consumption, maximizing safety by avoiding no-fly zones and high-turbulence regions, and ensuring smooth maneuverability within kinematic limits. This study presents an enhanced adaptation of the Task Allocation and Archive-Guided Mutation Particle Swarm Optimization (TAMOPSO) algorithm to address these challenges. In the proposed framework, each candidate path is encoded as a sequence of discrete 3D waypoints, while dynamic task allocation partitions the swarm into role-specific subpopulations: global explorers for broad route discovery, local refiners for obstacle-proximal optimization, and altitude managers for vertical profile adjustment. An external archive of nondominated solutions, maintained through a uniform contribution index, preserves Pareto-front diversity and guides adaptive Lévy-flight mutations that balance global exploration with local refinement according to the swarm’s convergence state. The algorithm’s effectiveness is evaluated across benchmark terrains of varying complexity, including scenarios with seven and ten peaks, obstacle clusters, and restricted airspace constraints. Comparative results against fourteen baseline algorithms demonstrate that TAMOPSO achieves up to 60\% reduction in total flight distance, and 47\% faster convergence on average, while producing smoother trajectories and more uniformly distributed Pareto fronts. Extensive loop-based Monte Carlo experiments were implemented in the MATLAB environment, confirming the statistical robustness, computational efficiency, and scalability of the proposed approach. Overall, the integration of role-based task allocation and archive-driven adaptive mutation establishes TAMOPSO as a powerful and versatile framework for intelligent, real-time UAV path optimization in complex 3D mission environments.




<img width="1920" height="698" alt="Fig abstract TAMOPSO" src="https://github.com/user-attachments/assets/608a0d0e-4d0a-455b-9fc1-99c2c2d8522a" />



# 3D UAV Path Optimization Using TAMOPSO


[![Journal](https://img.shields.io/badge/Journal-Scientific%20Reports-blue)](https://www.nature.com/articles/s41598-026-42372-8)
[![Year](https://img.shields.io/badge/Year-2026-green)](https://doi.org/10.1038/s41598-026-42372-8)
[![Language](https://img.shields.io/badge/Language-MATLAB-orange)](https://www.mathworks.com/products/matlab.html)
[![Research](https://img.shields.io/badge/Research-UAV%20Path%20Optimization-purple)](https://www.nature.com/articles/s41598-026-42372-8)
[![Algorithm](https://img.shields.io/badge/Algorithm-TAMOPSO-red)](https://www.nature.com/articles/s41598-026-42372-8)
[![Optimization](https://img.shields.io/badge/Optimization-Multi--Objective-blue)](https://www.nature.com/articles/s41598-026-42372-8)
[![Dimension](https://img.shields.io/badge/Environment-3D%20Optimization-purple)](https://www.nature.com/articles/s41598-026-42372-8)
[![PSO](https://img.shields.io/badge/Method-Particle%20Swarm%20Optimization-orange)](https://www.nature.com/articles/s41598-026-42372-8)
[![Task Allocation](https://img.shields.io/badge/Method-Dynamic%20Task%20Allocation-green)](https://www.nature.com/articles/s41598-026-42372-8)
[![Mutation](https://img.shields.io/badge/Mutation-Adaptive%20L%C3%A9vy%20Flight-yellow)](https://www.nature.com/articles/s41598-026-42372-8)
[![Pareto](https://img.shields.io/badge/Archive-Pareto%20Optimization-blueviolet)](https://www.nature.com/articles/s41598-026-42372-8)
[![UCI](https://img.shields.io/badge/Metric-Uniform%20Contribution%20Index-teal)](https://www.nature.com/articles/s41598-026-42372-8)
[![Application](https://img.shields.io/badge/Application-UAV%20Navigation-success)](https://www.nature.com/articles/s41598-026-42372-8)
[![Path Planning](https://img.shields.io/badge/Task-3D%20Path%20Planning-blue)](https://www.nature.com/articles/s41598-026-42372-8)
[![Collision Avoidance](https://img.shields.io/badge/Feature-Obstacle%20Avoidance-critical)](https://www.nature.com/articles/s41598-026-42372-8)
[![Terrain](https://img.shields.io/badge/Simulation-3D%20Terrain-orange)](https://www.nature.com/articles/s41598-026-42372-8)
[![Benchmark](https://img.shields.io/badge/Benchmark-14%20Algorithms-informational)](https://www.nature.com/articles/s41598-026-42372-8)
[![Simulation](https://img.shields.io/badge/Scenarios-7%20Peak%20%7C%2010%20Peak-green)](https://www.nature.com/articles/s41598-026-42372-8)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2024b-orange)](https://www.mathworks.com/products/matlab.html)
[![Platform](https://img.shields.io/badge/Platform-Windows%2011-blue)](https://www.microsoft.com/windows)
[![Source Code](https://img.shields.io/badge/Source%20Code-GitHub-black?logo=github)](https://github.com/farhoudrasoulie/TAMOPSO)
[![DOI](https://img.shields.io/badge/DOI-10.1038%2Fs41598--026--42372--8-blue)](https://doi.org/10.1038/s41598-026-42372-8)
[![Open Access](https://img.shields.io/badge/Article-Open%20Access-brightgreen)](https://www.nature.com/articles/s41598-026-42372-8)
[![License](https://img.shields.io/badge/Article%20License-CC%20BY--NC--ND%204.0-lightgrey)](https://creativecommons.org/licenses/by-nc-nd/4.0/)



<img width="1200" height="190" alt="github_luxury_rainbow_wave" src="https://github.com/user-attachments/assets/3077a2fb-88a0-4786-a74f-0daff38cf851" />



<!-- Data and Metadata Availability -->
<p align="center">
  <img src="https://readme-typing-svg.demolab.com?font=Great+Vibes&size=38&duration=3000&pause=1000&color=D8B46A&center=true&vCenter=true&width=935&height=65&lines=Data+and+Metadata+Availability"
       alt="Data and Metadata Availability" />
</p>

<p align="justify">
Readers and users of this GitHub repository are kindly requested to consider the following information when reviewing the research materials. For ease of access, reference, and reproducibility, the relevant data and associated metadata have been collected, organized, and made available in the following directory: <strong><code>Data and Metadata Availability TAMOPSO 2026 and Data and Metadata Availability Sim Version V2 (Also, see Repository TAMOPSO)</code></strong>. This directory provides a centralized location for accessing the materials and supporting information related to the study.
</p>

<p align="justify">
  The following figures illustrate simulations conducted in two terrain environments: a relatively simple environment with lower complexity and a more challenging environment with higher terrain complexity. Further details, simulation configurations, and results are available in the published article and this GitHub repository.
</p>


## An initial 3D visualization of the terrain used in two flight scenarios: a a simple landscape featuring seven peaks of moderate complexity, and b a more challenging environment containing ten distinct peaks.
<img width="1770" height="1388" alt="41598_2026_42372_Fig4_HTML" src="https://github.com/user-attachments/assets/e4e490d7-5393-4d79-bf4f-3a07e31553a8" />


## Schematic depiction of Earth’s terrain boundary lines: a simple environment with seven distinct mountain peaks, and b complex environment with ten mountain peaks.
<img width="1770" height="948" alt="41598_2026_42372_Fig5_HTML" src="https://github.com/user-attachments/assets/51dc1582-ec89-444f-9a77-2972de9f0b90" />




## Overview
This repository contains the source code used in the study:

**"3D UAV Path Optimization Using a Task-Allocation and Archive-Guided Mutation Particle Swarm Optimization Algorithm"**


<img width="350" height="350" alt="Flying Dji Mavic GIF by Banggood" src="https://github.com/user-attachments/assets/b1fb83bb-60e5-4a00-935e-cf5902901d4d" />

<img src="assets/github_luxury_rainbow_wave.gif"
       alt="Animated Luxury Rainbow Wave"
       width="100%">




The project implements a three-dimensional unmanned aerial vehicle (UAV) flight-path planning framework based on the Task Allocation and Archive-Guided Mutation Particle Swarm Optimization (TAMOPSO) algorithm.

The objective is to generate safe, efficient, and smooth UAV trajectories in complex environments while simultaneously optimizing multiple conflicting criteria, including:

- Flight distance minimization
- Energy consumption reduction
- Obstacle and no-fly-zone avoidance
- Trajectory smoothness under UAV kinematic constraints
- Pareto-front diversity

---

## Algorithm Description

Each candidate UAV path is encoded as a sequence of discrete 3D waypoints.

The TAMOPSO framework divides the swarm dynamically into role-based subpopulations:

- **Global explorers** – perform large-scale search of the environment
- **Local refiners** – optimize paths near obstacles and constraints
- **Altitude managers** – adjust vertical flight profiles

An external archive maintains nondominated solutions using a uniform contribution index.  
Adaptive Lévy-flight mutation operators guide exploration and exploitation according to swarm convergence status.

---

## Repository Structure


main.m # Main simulation entry point
TAMOPSO.m # Core optimization algorithm
initialization.m # Population initialization
fitness_function.m # Multi-objective evaluation
environment.m # Terrain and obstacle generation

/data
terrain_maps.mat # Benchmark terrain configurations

/results_example
sample_output.mat # Example output results

<img width="1324" height="303" alt="image" src="https://github.com/user-attachments/assets/6c186db0-00b3-4161-b622-c7d6369e3dd2" />

## Requirements

The code was developed and tested using the following environment:

### Software
- MATLAB R2024b (or later recommended)

### Operating System
- Windows 10/11, macOS, or Linux (platform independent)

### MATLAB Toolboxes
The following MATLAB toolboxes are required:

- Optimization Toolbox
- Statistics and Machine Learning Toolbox
- Global Optimization Toolbox (if available)

### Hardware (Recommended)
<img width="430" height="427" alt="Drone Cardinal GIF by Product Hunt" src="https://github.com/user-attachments/assets/cb6b2fe2-4463-45fa-a0a5-8c391163585a" />

- Processor: Intel i7 / equivalent or higher
- RAM: Minimum 8 GB (16 GB recommended for Monte Carlo simulations)

### Dependencies
No external libraries or third-party packages are required.  
All algorithms are implemented using native MATLAB functions.

### Installation
1. Download or clone the repository.
2. Extract files (if downloaded as ZIP).
3. Open MATLAB.
4. Set the repository folder as the working directory.
5. Run:


https://github.com/farhoudrasoulie/TAMOPSO.git






# 3D UAV Path Optimization Using TAMOPSO
## Task-Allocation and Archive-Guided Mutation Particle Swarm Optimization

<img width="480" height="332" alt="Drones Camera Drone GIF by DJI México" src="https://github.com/user-attachments/assets/ca306bbd-625d-48e3-979c-1036ccfaf417" />


---

## 1. Overview

This repository accompanies the research publication:

**"3D UAV path optimization using a task-allocation and archive-guided mutation particle swarm optimization algorithm."**

The paper presents an enhanced multi-objective Particle Swarm Optimization (PSO) framework, called **Task-Allocation and Archive-Guided Mutation Particle Swarm Optimization (TAMOPSO)**, for three-dimensional Unmanned Aerial Vehicle (UAV) flight-path planning.

The proposed approach addresses the challenges of autonomous UAV navigation in complex three-dimensional environments containing irregular terrain, obstacles, restricted airspace, and flight-dynamics constraints.

Conventional optimization algorithms can suffer from premature convergence, insufficient exploration, and poor diversity among Pareto-optimal solutions.

TAMOPSO addresses these limitations by integrating three specialized mechanisms:

1. Dynamic Task Allocation (DTA).
2. Archive-Guided Adaptive Lévy-Flight Mutation (ALM).
3. Uniform Contribution Index (UCI) for maintaining Pareto-front diversity.

The proposed algorithm divides the particle swarm into three functional groups:

- Global Explorers.
- Local Refiners.
- Altitude Managers.

Each group performs a specialized optimization task, allowing the algorithm to balance global exploration, local refinement, and vertical trajectory optimization.

The external archive stores nondominated solutions and guides the evolution of the swarm through historical optimization information.

The proposed framework is evaluated using MATLAB simulations involving seven-peak and ten-peak three-dimensional terrain environments.

---

## 2. Research Objectives

The main objectives of this research are:

- Develop an efficient optimization algorithm for 3D UAV path planning.
- Minimize total UAV flight distance.
- Reduce flight energy consumption.
- Improve obstacle avoidance and safety.
- Avoid restricted and no-fly zones.
- Maintain UAV kinematic feasibility.
- Improve trajectory smoothness.
- Prevent premature convergence.
- Maintain a diverse Pareto-optimal solution set.
- Improve the exploration-exploitation balance.
- Evaluate computational efficiency and optimization stability.
- Support efficient UAV navigation in complex three-dimensional environments.

---

## 3. Proposed TAMOPSO Architecture

The proposed algorithm integrates multiple optimization mechanisms into a unified multi-objective PSO framework.

### 3.1 Particle Initialization

The algorithm begins by randomly initializing a population of particles within the feasible three-dimensional search space.

Each particle represents a candidate UAV flight path encoded as a sequence of 3D waypoints.

A candidate trajectory can be represented as:

```text
P = [P1, P2, ..., Pn]
```

Each waypoint contains:

```text
Pi = (xi, yi, zi)
```

The initial population provides a collection of candidate flight trajectories for optimization.

### 3.2 Dynamic Task Allocation

TAMOPSO dynamically divides the particle population into three specialized subpopulations.

**A. Global Explorers**

Global Explorers are responsible for searching unexplored regions of the solution space.

Their primary objectives include:

- Discovering alternative flight paths.
- Exploring different terrain corridors.
- Avoiding premature convergence.
- Maintaining global search diversity.

**B. Local Refiners**

Local Refiners focus on improving promising candidate trajectories.

Their primary objectives include:

- Refining waypoint positions.
- Improving obstacle clearance.
- Reducing unnecessary path length.
- Improving trajectory quality.
- Exploiting promising local solutions.

**C. Altitude Managers**

Altitude Managers focus on the vertical component of UAV path optimization.

Their responsibilities include:

- Adjusting waypoint altitudes.
- Maintaining permissible flight-height limits.
- Avoiding high terrain regions.
- Improving altitude profiles.
- Reducing unnecessary vertical movements.

This role-based organization allows different particles to specialize in different aspects of the path-planning problem.

### 3.3 Particle Evolution Contribution Rate Index (PECRI)

The Particle Evolution Contribution Rate Index is used to evaluate the contribution of individual particles during optimization.

The index helps determine the allocation of particles to specialized subpopulations.

A particle's improvement contribution is calculated using its previous and current objective values.

The allocation mechanism supports the dynamic adjustment of exploration and exploitation activities.

### 3.4 Archive-Guided Optimization

An external archive stores nondominated solutions discovered throughout the optimization process.

The archive acts as a memory mechanism, preserving high-quality candidate trajectories.

These solutions provide guidance for future particle updates and help maintain diversity across the Pareto front.

### 3.5 Uniform Contribution Index (UCI)

The Uniform Contribution Index evaluates the contribution of archived solutions to Pareto-front diversity.

The index helps identify highly concentrated regions of the objective space.

Solutions with relatively low contribution are candidates for removal or replacement when maintaining the archive.

This process improves the distribution of nondominated solutions and reduces excessive clustering.

### 3.6 Adaptive Lévy-Flight Mutation

The algorithm uses Lévy-flight-based mutation to improve exploration and escape local optima.

Particles that fail to improve over a specified number of iterations may undergo archive-guided mutation.

The mutation process uses information from previously discovered high-quality solutions.

Its intensity is adapted according to the swarm's convergence behavior.

This mechanism allows occasional long-distance movements during exploration and smaller adjustments during local refinement.

---

## 4. Mathematical Formulation

The proposed UAV path-planning problem is based on multi-objective optimization.

### 4.1 Path Representation

A UAV path is represented by a sequence of three-dimensional waypoints:

\[
P = \{(x_i,y_i,z_i)\}_{i=1}^{N}
\]

Where:

- \(x_i\): X-coordinate.
- \(y_i\): Y-coordinate.
- \(z_i\): Altitude coordinate.
- \(N\): Number of waypoints.

### 4.2 Bi-Objective Optimization Model

The paper formulates its main optimization problem as:

\[
\min_P F(P)=[f_1(P),f_2(P)]
\]

Where:

- \(f_1\) represents total path length.
- \(f_2\) represents composite flight risk.

### 4.3 Objective 1: Total Flight Distance

The total 3D flight distance is defined as:

\[
f_1(P)=
\sum_{i=1}^{N-1}
\sqrt{
(x_{i+1}-x_i)^2+
(y_{i+1}-y_i)^2+
(z_{i+1}-z_i)^2
}
\]

The objective is to minimize the total distance traveled by the UAV.

### 4.4 Objective 2: Composite Flight Risk

The composite risk function includes several safety-related components:

\[
f_2(P)=
\sum_{i=1}^{N}
\left[
w_1R_{obs}(i)+
w_2R_{nfz}(i)+
w_3R_{dyn}(i)+
w_4R_{kin}(i)
\right]
\]

Where:

- \(R_{obs}\): Obstacle-proximity risk.
- \(R_{nfz}\): No-fly-zone risk.
- \(R_{dyn}\): Dynamic and environmental risk.
- \(R_{kin}\): Kinematic constraint risk.
- \(w_1,w_2,w_3,w_4\): Risk weighting coefficients.

#### Obstacle-Proximity Risk

\[
R_{obs}(i)=
\exp\left(-\frac{d_{obs}(i)}{\sigma_1}\right)
\]

#### No-Fly-Zone Risk

The penalty increases when a waypoint enters a restricted zone.

#### Dynamic Risk

The dynamic risk considers velocity-related variations and wind uncertainty.

\[
R_{dyn}(i)=
\frac{\Delta v(i)}{v_{max}}
+\gamma_1\sigma_{wind}(i)
\]

#### Kinematic Risk

The kinematic risk considers turning and climbing constraints.

\[
R_{kin}(i)=
\left(\frac{\theta_i}{\theta_{max}}\right)^2+
\left(\frac{R_{min}}{R_i}\right)^2
\]

The optimization process seeks paths that minimize both flight distance and safety-related risk.

**Note:** The article also discusses additional path refinement considerations, including smoothness, altitude management, and control effort. These should be distinguished from the core bi-objective formulation when implementing the model.

---

## 5. Optimization Mechanisms

### 5.1 Particle Velocity Update

Each particle updates its velocity using a PSO-based mechanism.

The update depends on:

- Inertia weight.
- Cognitive coefficient.
- Social coefficient.
- Personal best position.
- Subpopulation-specific best position.

Different particle roles use different search tendencies.

The inertia weight is dynamically adjusted during optimization to support the exploration-exploitation balance.

### 5.2 External Archive

The archive stores nondominated solutions.

Its main functions include:

- Preserving elite trajectories.
- Maintaining Pareto-front diversity.
- Guiding particle evolution.
- Supporting archive-guided mutation.

### 5.3 Uniform Contribution Index

The contribution index is defined as:

\[
UCI(x_i)=
\frac{1}{
1+\sum_{j\ne i}
e^{-\|f(x_i)-f(x_j)\|_2}
}
\]

This index evaluates the distribution of solutions in objective space.

### 5.4 Lévy-Flight Mutation

The archive-guided mutation mechanism is expressed as:

\[
x_i'=x_i+
\alpha\cdot Levy(\lambda)\cdot(x_i-x_a)
\]

Where:

- \(x_i\): Current particle position.
- \(x_i'\): Mutated particle position.
- \(x_a\): Selected archived solution.
- \(\alpha\): Mutation scaling coefficient.
- \(\lambda\): Lévy distribution parameter.

The mutation mechanism introduces adaptive perturbations to improve optimization diversity.

---

## 6. Software Requirements

The original research implementation was developed and evaluated using MATLAB.

### 6.1 Programming Environment

| Component | Research Configuration |
|---|---|
| Programming Language | MATLAB |
| MATLAB Version | R2024b |
| Operating System | Windows 11 |
| Simulation Environment | MATLAB |
| Optimization Method | TAMOPSO |
| Evaluation | Loop-based Monte Carlo experiments |

These specifications reflect the environment reported in the original publication.

### 6.2 Recommended Development Tools

- MATLAB Editor.
- MATLAB Command Window.
- MATLAB plotting and visualization capabilities.
- MATLAB numerical computation environment.

Additional toolboxes should only be installed when required by the actual source-code implementation.

### 6.3 Numerical Computing

The algorithm relies on numerical calculations involving:

- Three-dimensional coordinates.
- Particle positions and velocities.
- Euclidean distances.
- Multi-objective fitness functions.
- Pareto dominance.
- Archive management.
- Lévy-flight mutation.
- Statistical evaluation.

---

## 7. Hardware Requirements

### 7.1 Hardware Used in the Research

The publication reports the following experimental computer configuration:

| Component | Specification |
|---|---|
| Processor | Intel Core i7-14700H |
| Operating System | Windows 11 |
| Software | MATLAB R2024b |

The article does not specify the system RAM or GPU configuration.

### 7.2 Computational Considerations

The required computing resources depend on:

- Swarm population size.
- Number of UAV waypoints.
- Maximum optimization iterations.
- Number of benchmark algorithms.
- Number of Monte Carlo runs.
- Archive capacity.
- Terrain complexity.

A modern multicore workstation with sufficient RAM is recommended for reproducing and extending the experimental evaluation.

A dedicated GPU is not identified as a requirement in the publication.

---

## 8. Experimental Environment

The proposed algorithm is evaluated using synthetic three-dimensional terrain environments.

Two main scenarios are considered.

### 8.1 Scenario 1: Seven-Peak Terrain

The first environment contains seven isolated terrain peaks with moderate elevation and relatively low spatial complexity.

This scenario is used to evaluate:

- Baseline trajectory optimization.
- Global exploration.
- Local refinement.
- Path smoothness.
- Convergence behavior.
- Obstacle avoidance.

### 8.2 Scenario 2: Ten-Peak Terrain

The second environment contains ten densely distributed peaks with varying heights and slopes.

This environment introduces greater spatial complexity and more constrained navigation corridors.

The objective is to evaluate algorithm robustness under more challenging terrain conditions.

### 8.3 Simulation Boundaries

The reported search volume is:

\[
1000\times1000\times150\text{ m}
\]

Initial waypoint:

\[
P_{start}=(200,100,140)\text{ m}
\]

Destination waypoint:

\[
P_{end}=(800,800,140)\text{ m}
\]

These parameters define the main search environment described in the publication.

---

## 9. TAMOPSO Algorithm Workflow

The optimization process follows these stages:

1. Initialize the particle swarm.
2. Generate candidate UAV trajectories.
3. Evaluate the multi-objective fitness values.
4. Calculate particle contribution and assign functional roles.
5. Update particle velocities and positions.
6. Evaluate candidate trajectories.
7. Update the external archive.
8. Calculate the Uniform Contribution Index.
9. Remove or replace redundant archive members.
10. Apply adaptive Lévy-flight mutation to stagnated particles.
11. Update nondominated solutions.
12. Repeat until the termination condition is satisfied.
13. Select and visualize Pareto-optimal trajectories.

The final output is a collection of optimized UAV trajectories representing different trade-offs between flight distance and safety.

---

## 10. Benchmark Algorithms

The research compares TAMOPSO against fourteen baseline path-planning and optimization methods.

The evaluated methods include conventional and enhanced optimization approaches such as:

- Particle Swarm Optimization (PSO).
- Genetic Algorithm (GA).
- Differential Evolution (DE).
- Ant Colony Algorithm (ACA).
- Hybrid GA-PSO.
- Improved PSO.
- Adapted Rapidly-exploring Random Tree (RRT).
- Navigation-variable MOPSO.
- Other evolutionary and metaheuristic optimization methods.

The comparisons evaluate convergence behavior, path quality, flight cost, and optimization efficiency.

---

## 11. Experimental Results

The original publication reports improvements in both optimization performance and trajectory quality.

### 11.1 Overall Reported Improvements

| Performance Indicator | Reported Improvement |
|---|---:|
| Total flight distance | Up to 60% reduction |
| Average convergence speed | Up to 47% faster |
| Trajectory quality | Smoother paths |
| Pareto-front distribution | More uniform |
| Optimization stability | Improved |

These improvements are reported by the authors relative to their evaluated baseline methods.

### 11.2 Seven-Peak Terrain Results

The reported TAMOPSO results include:

| Metric | Result |
|---|---:|
| Average path length | 1023.6 m |
| Energy consumption | 845.2 J |
| Smoothness index | 0.96 |
| Normalized flight cost | 1.00 |
| Success rate | 100% |
| Standard deviation of path cost | 0.012 |
| Convergence Stability Index | 0.96 |
| Average runtime | 1.84 s |
| Memory footprint | 32.1 MB |

These values correspond to the seven-peak experimental scenario.

### 11.3 Ten-Peak Terrain Results

The reported results include:

| Metric | Result |
|---|---:|
| Average path length | 1257.4 m |
| Energy consumption | 996.5 J |
| Smoothness index | 0.94 |
| Normalized flight cost | 1.00 |
| Obstacle clearance | 52.7 m |
| Convergence iterations | 148 |

These values correspond to the more complex ten-peak terrain scenario.

All reported results should be interpreted within the simulation conditions and benchmark configurations used in the original publication.

They are not independent experimental results generated by this repository.

---

## 12. Ablation Study

The publication evaluates the contribution of the three main TAMOPSO mechanisms.

Four configurations are compared:

### Full TAMOPSO

Includes:

- Dynamic Task Allocation.
- Adaptive Lévy-Flight Mutation.
- Uniform Contribution Index.

### TAMOPSO Without Dynamic Task Allocation

Evaluates the impact of removing role-based particle specialization.

The removal of this component reduces the ability to balance global exploration and local refinement.

### TAMOPSO Without Lévy-Flight Mutation

Evaluates the impact of removing adaptive mutation.

The reported effect includes slower convergence and reduced global exploration.

### TAMOPSO Without UCI

Evaluates the impact of removing archive contribution control.

The reported effect includes a less uniformly distributed Pareto front and reduced solution diversity.

The ablation results support the contribution of all three mechanisms to the overall optimization performance.

---

## 13. Repository Structure

The following structure is recommended for organizing the research implementation and supporting materials.

```text
TAMOPSO-3D-UAV-Path-Optimization/
│
├── README.md
│
├── paper/
│   └── README.md
│
├── src/
│   ├── tamopso/
│   │   ├── initialization/
│   │   ├── task_allocation/
│   │   ├── velocity_update/
│   │   ├── archive/
│   │   ├── uci/
│   │   └── levy_mutation/
│   │
│   ├── objective_functions/
│   │   ├── path_length/
│   │   ├── obstacle_risk/
│   │   ├── no_fly_zones/
│   │   ├── dynamic_risk/
│   │   └── kinematic_constraints/
│   │
│   ├── path_planning/
│   ├── terrain_generation/
│   └── visualization/
│
├── experiments/
│   ├── seven_peak/
│   ├── ten_peak/
│   ├── benchmark_comparison/
│   ├── monte_carlo/
│   └── ablation_study/
│
├── algorithms/
│   ├── pso/
│   ├── mopso/
│   ├── ga/
│   ├── de/
│   ├── aca/
│   └── baseline_methods/
│
├── results/
│   ├── trajectories/
│   ├── convergence/
│   ├── performance/
│   ├── statistics/
│   └── figures/
│
├── documentation/
│   ├── mathematical_model.md
│   ├── algorithm_architecture.md
│   ├── experimental_setup.md
│   └── reproduction_guide.md
│
├── datasets/
│   ├── simple_terrain/
│   └── complex_terrain/
│
├── tests/
│
├── LICENSE
└── .gitignore
```

This structure is a recommended organization for the research project. The official MATLAB implementation should remain the authoritative source for actual filenames and execution scripts.

---

## 14. Installation

### 14.1 Clone the Original Source Code

The original MATLAB implementation is publicly identified in the research paper.

```bash
git clone https://github.com/farhoudrasoulie/TAMOPSO.git
```

Enter the project directory:

```bash
cd TAMOPSO
```

### 14.2 Install MATLAB

Install MATLAB R2024b or a compatible version.

The research experiments were conducted using:

- MATLAB R2024b.
- Windows 11.
- Intel Core i7-14700H.

### 14.3 Configure the Project

1. Open MATLAB.
2. Navigate to the cloned repository.
3. Set the project directory as the MATLAB working directory.
4. Add the required source directories to the MATLAB path if needed.
5. Review the simulation configuration and algorithm parameters.

---

## 15. Execution

The original project contains the MATLAB implementation and evaluation scripts referenced by the publication.

To execute the research implementation:

1. Clone the original repository.
2. Open the project in MATLAB.
3. Review its included scripts and configuration files.
4. Select the appropriate experiment or evaluation script.
5. Execute the simulation.
6. Save the generated trajectories, convergence curves, and performance measurements.

The exact main-script filename and command should be taken from the current source repository rather than assumed.

---

## 16. Reproducibility

To reproduce the published experiments, maintain the following configurations:

- MATLAB version.
- Operating system.
- CPU configuration.
- Particle population size.
- Maximum number of iterations.
- Inertia-weight settings.
- Cognitive and social coefficients.
- Archive configuration.
- Lévy-flight parameters.
- Stagnation threshold.
- Terrain geometry.
- Initial UAV position.
- Destination position.
- Objective-function weights.
- Monte Carlo experiment configuration.
- Benchmark algorithm parameters.

The publication reports inertia-weight bounds:

\[
\omega_{max}=0.9
\]

\[
\omega_{min}=0.3
\]

The cognitive and social coefficients are selected within:

\[
c_1,c_2\in[1.5,2.5]
\]

Other algorithm parameters should be obtained from the paper's experimental configuration and original MATLAB source code.

---

## 17. Future Research Directions

Potential extensions include:

- Dynamic 3D urban environments.
- Real-time UAV trajectory replanning.
- Integration with onboard sensing.
- Real-world UAV flight validation.
- Multi-UAV cooperative path planning.
- Wind-aware trajectory optimization.
- Energy-aware autonomous navigation.
- Integration with reinforcement learning.
- Hybrid PSO and model predictive control.
- Hardware-in-the-loop experiments.
- GPU-accelerated optimization.
- Integration with intelligent air traffic management systems.

---


## 18. Citation

Please cite the original scientific publication when using this research.

**Title:**

3D UAV path optimization using a task-allocation and archive-guided mutation particle swarm optimization algorithm

**Authors:**

Fariborz Rasoulie and Saeid Pashazadeh

**Journal:**

Scientific Reports

**Volume:** 16

**Article Number:** 24356

**Year:** 2026

**Published:** May 27, 2026

**DOI:**

10.1038/s41598-026-42372-8

**Official Publication:**

https://www.nature.com/articles/s41598-026-42372-8

**Original MATLAB Implementation:**

https://github.com/farhoudrasoulie/TAMOPSO

### BibTeX

```bibtex
@article{Rasoulie2026TAMOPSO,
  title={3D UAV path optimization using a task-allocation
  and archive-guided mutation particle swarm optimization algorithm},
  author={Rasoulie, Fariborz and Pashazadeh, Saeid},
  journal={Scientific Reports},
  volume={16},
  article={24356},
  year={2026},
  doi={10.1038/s41598-026-42372-8}
}
```

---

## 19. License and Copyright

The scientific article is published under the Creative Commons Attribution-NonCommercial-NoDerivatives 4.0 International License (CC BY-NC-ND 4.0).

The article's license does not automatically establish the license of the associated MATLAB source code.

Please refer to the original GitHub repository's LICENSE file for the applicable software licensing conditions.

Third-party libraries and resources remain subject to their respective licenses.

---

## 20. Acknowledgment

This repository accompanies research on intelligent three-dimensional UAV path planning and multi-objective optimization.

The project focuses on the integration of dynamic task allocation, archive-guided evolutionary search, adaptive Lévy-flight mutation, and Pareto-front diversity management to produce safe and energy-efficient UAV flight trajectories.

The research provides a foundation for further development in autonomous navigation, intelligent flight-path optimization, and advanced UAV mission planning.

---

## Research Keywords

- TAMOPSO
- UAV Path Planning
- 3D Path Optimization
- Particle Swarm Optimization
- Multi-Objective Optimization
- Dynamic Task Allocation
- Archive-Guided Mutation
- Lévy Flight
- Uniform Contribution Index
- Pareto Optimization
- Collision Avoidance
- Obstacle Avoidance
- Energy-Efficient Navigation
- MATLAB
- Autonomous UAVs
- Computational Intelligence

---

**Original Research Article:**

https://www.nature.com/articles/s41598-026-42372-8

**Original MATLAB Code:**

https://github.com/farhoudrasoulie/TAMOPSO


https://github.com/user-attachments/assets/df0c3d60-0411-4b55-86e2-3ff210318ed0


https://github.com/user-attachments/assets/bc920eb2-f46d-4754-83eb-f829a2cdb392
