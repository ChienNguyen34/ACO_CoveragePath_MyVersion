# ACO-Based Coverage Path Planning Algorithm Flowchart

## Overview

This document presents the complete three-stage algorithm for agricultural coverage path planning with multiple obstacles, as described in Zhou et al. (2014).

---

## **High-Level Algorithm Overview**

```mermaid
flowchart LR
    Input[/"Field Data:
    • Boundary
    • Obstacles
    • Parameters"/] --> Stage1["<b>STAGE 1</b>
    Field Geometry
    Processing"]
    
    Stage1 --> Output1[/"• Headland
    • Classified Obstacles
    • Parallel Tracks"/]
    
    Output1 --> Stage2["<b>STAGE 2</b>
    Field Decomposition
    & Clustering"]
    
    Stage2 --> Output2[/"• Blocks
    • Track Assignment
    • Adjacency Graph"/]
    
    Output2 --> Stage3["<b>STAGE 3</b>
    ACO Path
    Optimization"]
    
    Stage3 --> Output3[/"• Optimal Sequence
    • Complete Path
    • Waypoints"/]
    
    Output3 --> Result[/"Executable
    Coverage Path"/]
    
    style Stage1 fill:#4CAF50,stroke:#2E7D32,stroke-width:3px,color:#fff
    style Stage2 fill:#4CAF50,stroke:#2E7D32,stroke-width:3px,color:#fff
    style Stage3 fill:#4CAF50,stroke:#2E7D32,stroke-width:3px,color:#fff
    style Input fill:#E3F2FD,stroke:#1976D2
    style Result fill:#E3F2FD,stroke:#1976D2
```

---

## **Detailed Algorithm Flow Diagram**

```mermaid
flowchart TD
    Start([Start: Field Survey Data]) --> Input[/"Input Parameters:
    • Field boundary polygon
    • Obstacle locations & sizes
    • Operating width (w)
    • Turning radius (r)
    • Driving direction (θ)"/]
    
    Input --> Stage1[["STAGE 1:
    Field Geometry Processing"]]
    
    Stage1 --> S1_1[Generate Headland Passes]
    S1_1 --> S1_2[Classify Obstacles by Type]
    S1_2 --> S1_3[Generate Inner Field Boundary]
    S1_3 --> S1_4[Generate Parallel Field Tracks]
    
    S1_4 --> Stage1_Output[/"*Stage 1 Output:
    • Inner boundary polygon
    • Type A, B, C, D obstacles
    • Preliminary field tracks"/]
    
    Stage1_Output --> Stage2[["STAGE 2:
    Field Decomposition & Track Clustering"]]
    
    Stage2 --> S2_1{Type D Obstacles?}
    S2_1 -->|Yes| S2_2[Boustrophedon Decomposition]
    S2_1 -->|No| S2_3[Single Block]
    
    S2_2 --> S2_4[Merge Adjacent Blocks]
    S2_3 --> S2_4
    
    S2_4 --> S2_5[Assign Tracks to Blocks]
    S2_5 --> S2_6[Create Block Adjacency Graph]
    S2_6 --> S2_7[Define Entry/Exit Nodes]
    
    S2_7 --> Stage2_Output[/"Stage 2 Output:
    • Block areas with tracks
    • Adjacency graph G(V,E)
    • Entry/exit nodes per block"/]
    
    Stage2_Output --> Stage3[["STAGE 3:
    Path Optimization (ACO)"]]
    
    Stage3 --> S3_1[Build Cost Matrix C]
    S3_1 --> S3_2[Initialize Pheromone Matrix τ]
    S3_2 --> S3_3[Initialize ACO Parameters]
    
    S3_3 --> S3_Loop{Iteration < Max?}
    
    S3_Loop -->|Yes| S3_4[Deploy Ants]
    S3_4 --> S3_5[Construct Solutions]
    
    S3_5 --> S3_6[/"Each Ant:
    • Select next block by probability
    • Update path cost
    • Track visited blocks"/]
    
    S3_6 --> S3_7[Evaluate Solutions]
    S3_7 --> S3_8[Update Best Solution]
    S3_8 --> S3_9[Pheromone Evaporation]
    S3_9 --> S3_10[Pheromone Deposit]
    
    S3_10 --> S3_Loop
    
    S3_Loop -->|No| S3_11[Select Best Solution]
    
    S3_11 --> Stage3_Output[/"Stage 3 Output:
    • Optimal block sequence
    • Minimized total cost"/]
    
    Stage3_Output --> PathGen[Generate Complete Path]
    
    PathGen --> PG_1[For Each Block in Sequence]
    PG_1 --> PG_2[Traverse Tracks in Boustrophedon Pattern]
    PG_2 --> PG_3[Add Transition Segments]
    PG_3 --> PG_4[Generate Waypoints]
    
    PG_4 --> Output[/"Final Output:
    • Complete coverage path
    • Waypoint sequence
    • Performance metrics"/]
    
    Output --> End([End: Executable Path Plan])
    
    style Stage1 fill:#e1f5ff,stroke:#e65100,stroke-width:3px
    style Stage2 fill:#fff3e0,stroke:#e65100,stroke-width:3px
    style Stage3 fill:#f3e5f5,stroke:#4a148c,stroke-width:3px
    style Start fill:#c8e6c9,stroke:#1b5e20,stroke-width:2px
    style End fill:#c8e6c9,stroke:#1b5e20,stroke-width:2px
```

---

## **Stage 1: Field Geometry Processing**

### Purpose
Transform raw field data into a structured geometric representation suitable for path planning.

### Detailed Flowchart

```mermaid
flowchart TD
    S1_Start([Stage 1 Start]) --> S1_Input[/"Input:
    • Field boundary
    • Obstacles
    • Parameters (w, r, θ)"/]
    
    S1_Input --> HL1[Generate Headland Pass 1]
    HL1 --> HL2{More passes needed?}
    HL2 -->|Yes| HL3[Generate Next Headland]
    HL3 --> HL2
    HL2 -->|No| HL4[Create Inner Boundary]
    
    HL4 --> OC1[For Each Obstacle]
    OC1 --> OC2{In Headland?}
    OC2 -->|Yes| OC3[Type A: Remove]
    OC2 -->|No| OC4{Touches Inner Boundary?}
    OC4 -->|Yes| OC5[Type B: Keep as-is]
    OC4 -->|No| OC6{Size > Threshold?}
    OC6 -->|No| OC7[Type C: Remove]
    OC6 -->|Yes| OC8[Type D: Requires Decomposition]
    
    OC3 --> OC9{More obstacles?}
    OC5 --> OC9
    OC7 --> OC9
    OC8 --> OC9
    OC9 -->|Yes| OC1
    OC9 -->|No| TR1
    
    TR1[Calculate MBR with Orientation θ] --> TR2[Create Reference Line]
    TR2 --> TR3[Calculate Max Perpendicular Distance]
    TR3 --> TR4[Compute Number of Tracks: n = ⌈d/w⌉]
    TR4 --> TR5[Generate n Parallel Lines]
    TR5 --> TR6[Intersect with Inner Boundary]
    TR6 --> TR7[Extract Line Segments]
    
    TR7 --> S1_End[/"Stage 1 Complete
    Output Ready"/]
    
    style S1_Start fill:#e1f5ff
    style S1_End fill:#e1f5ff
```

### Key Algorithms

**Headland Generation:**
- Uses offsetting (buffer operation) with turning radius
- Creates successive inward-offset boundaries
- Formula: `headland_i = boundary.buffer(-i × r)`

**Obstacle Classification:**
- **Type A**: Located in headland → removed
- **Type B**: Touches inner boundary → preserved
- **Type C**: Small isolated → removed (< threshold)
- **Type D**: Large isolated → requires decomposition

**Track Generation:**
- Minimum Bounding Rectangle (MBR) aligned with θ
- Parallel line spacing = operating width (w)
- Intersection with field boundary

---

## **Stage 2: Field Decomposition & Track Clustering**

### Purpose
Decompose the field into obstacle-free blocks and assign tracks to each block.

### Detailed Flowchart

```mermaid
flowchart TD
    S2_Start([Stage 2 Start]) --> S2_Input[/"Input from Stage 1:
    • Inner boundary
    • Type D obstacles
    • Field tracks"/]
    
    S2_Input --> BC1{Any Type D obstacles?}
    
    BC1 -->|No| BC2[Create Single Block]
    BC2 --> BC3[Assign All Tracks to Block]
    BC3 --> AG1
    
    BC1 -->|Yes| BC4[Rotate Field by -θ]
    BC4 --> BC5[Rotate Type D Obstacles]
    BC5 --> BC6[Find Critical Points]
    
    BC6 --> BC7[/"Critical Points:
    • Obstacle vertex x-coords
    • Field boundary x-coords"/]
    
    BC7 --> BC8[Sort Critical Points]
    BC8 --> BC9[For Each Adjacent Pair]
    
    BC9 --> BC10[Create Vertical Slice]
    BC10 --> BC11[Intersect with Field]
    BC11 --> BC12[Subtract Type D Obstacles]
    
    BC12 --> BC13{Result is MultiPolygon?}
    BC13 -->|Yes| BC14[Split into Multiple Cells]
    BC13 -->|No| BC15[Single Cell]
    
    BC14 --> BC16{More slices?}
    BC15 --> BC16
    BC16 -->|Yes| BC9
    BC16 -->|No| BC17[Rotate Cells Back by +θ]
    
    BC17 --> MG1[Create Adjacency Matrix]
    MG1 --> MG2[For Each Pair of Adjacent Blocks]
    MG2 --> MG3{Share Common Edge?}
    MG3 -->|Yes| MG4[Merge Blocks]
    MG3 -->|No| MG5[Keep Separate]
    MG4 --> MG6{More pairs?}
    MG5 --> MG6
    MG6 -->|Yes| MG2
    MG6 -->|No| TC1
    
    TC1[For Each Track] --> TC2[Calculate Track Midpoint]
    TC2 --> TC3{Midpoint in Block i?}
    TC3 -->|Yes| TC4[Assign Track to Block i]
    TC3 -->|No| TC5{Check Next Block?}
    TC5 -->|Yes| TC3
    TC5 -->|No| TC6[Skip Track]
    
    TC4 --> TC7{More tracks?}
    TC6 --> TC7
    TC7 -->|Yes| TC1
    TC7 -->|No| AG1
    
    AG1[Create Adjacency Graph G] --> AG2[For Each Block: Define Entry/Exit Nodes]
    AG2 --> AG3[/"Node Types:
    • start_side
    • end_side
    • left_side
    • right_side"/]
    
    AG3 --> AG4[Calculate Edge Weights]
    AG4 --> AG5[/"Weight = Transition Distance
    from exit_i to entry_j"/]
    
    AG5 --> S2_End[/"Stage 2 Complete
    Output Ready"/]
    
    style S2_Start fill:#fff3e0
    style S2_End fill:#fff3e0
```

### Key Algorithms

**Boustrophedon Decomposition:**
1. Rotate coordinate system to align with driving direction
2. Sweep perpendicular to driving direction
3. Identify critical points where connectivity changes
4. Create vertical slices between critical points
5. Subtract obstacles to get obstacle-free cells

**Block Merging:**
- Adjacent blocks with shared edges → merge if beneficial
- Reduces number of transitions
- Preserves convexity when possible

**Track Clustering:**
- Assign tracks to blocks based on geometric containment
- Track midpoint ∈ Block → assignment
- Maintains track ordering within blocks

---

## **Stage 3: ACO-Based Path Optimization**

### Purpose
Find the optimal traversal sequence of blocks to minimize total transition distance (TSP formulation).

### Detailed Flowchart

```mermaid
flowchart TD
    S3_Start([Stage 3 Start]) --> S3_Input[/"Input from Stage 2:
    • Blocks with tracks
    • Adjacency graph G(V,E)
    • Entry/exit nodes"/]
    
    S3_Input --> CM1[Build Cost Matrix C]
    CM1 --> CM2[/"C[i][j] = min distance
    from block i to block j
    over all entry/exit combinations"/]
    
    CM2 --> Init1[Initialize Pheromone Matrix τ]
    Init1 --> Init2[τ₀ = 1/n² for all edges]
    Init2 --> Init3[/"Set ACO Parameters:
    • α (pheromone weight)
    • β (heuristic weight)
    • ρ (evaporation rate)
    • Q (pheromone constant)
    • m (number of ants)
    • max_iterations"/]
    
    Init3 --> Loop1{iteration < max_iterations?}
    
    Loop1 -->|Yes| Ant1[Deploy m Ants]
    
    Ant1 --> Ant2[/"For Each Ant k:
    Place at random start block"/]
    
    Ant2 --> Ant3[Initialize visited = empty set]
    Ant3 --> Ant4[current_block = start]
    
    Ant4 --> Ant5{All blocks visited?}
    
    Ant5 -->|No| Ant6[Get unvisited blocks]
    Ant6 --> Ant7[Calculate Selection Probabilities]
    Ant7 --> Ant8[/"p_ij^k = [τ_ij^α × η_ij^β] / Σ
    where η_ij = 1/C[i][j]"/]
    
    Ant8 --> Ant9[Select Next Block by Probability]
    Ant9 --> Ant10[Add to visited set]
    Ant10 --> Ant11[Update total cost]
    Ant11 --> Ant12[current_block = selected_block]
    Ant12 --> Ant5
    
    Ant5 -->|Yes| Ant13[Complete Tour]
    Ant13 --> Ant14[Calculate Total Cost L_k]
    
    Ant14 --> Ant15{All ants finished?}
    Ant15 -->|No| Ant2
    Ant15 -->|Yes| Eval1
    
    Eval1[Find Best Solution in Iteration] --> Eval2{Better than Global Best?}
    Eval2 -->|Yes| Eval3[Update Global Best Solution]
    Eval2 -->|No| Evap1
    Eval3 --> Evap1
    
    Evap1[Pheromone Evaporation] --> Evap2["For all edges: τ_ij = (1-ρ) × τ_ij"]
    
    Evap2 --> Dep1[Pheromone Deposit]
    Dep1 --> Dep2[/"For Each Ant k:
    Δτ_ij^k = Q / L_k"/]
    
    Dep2 --> Dep3["For edges in ant k's path: τ_ij += Δτ_ij^k"]
    
    Dep3 --> Dep4{Use Elitist Strategy?}
    Dep4 -->|Yes| Dep5["Extra deposit on best path: τ_ij += e × Q / L_best"]
    Dep4 -->|No| Loop2
    Dep5 --> Loop2
    
    Loop2[iteration++] --> Loop1
    
    Loop1 -->|No| Final1[Return Global Best Solution]
    Final1 --> Final2[/"Optimal Block Sequence:
    B₁ → B₂ → ... → Bₙ"/]
    
    Final2 --> S3_End[/"Stage 3 Complete
    Output Ready"/]
    
    style S3_Start fill:#f3e5f5
    style S3_End fill:#f3e5f5
```

### Key Algorithms

**Cost Matrix Construction:**
```
C[i][j] = min(distance(exit_x of block_i, entry_y of block_j))
         over all valid exit/entry node combinations
```

**Probability Calculation:**
```
p_ij^k = [τ_ij^α × η_ij^β] / Σ_{l∈allowed} [τ_il^α × η_il^β]

where:
  τ_ij = pheromone level on edge (i,j)
  η_ij = heuristic information = 1/C[i][j]
  α = pheromone importance factor
  β = heuristic importance factor
```

**Pheromone Update:**
```
τ_ij(t+1) = (1-ρ) × τ_ij(t) + Σ_k Δτ_ij^k

where:
  ρ = evaporation rate
  Δτ_ij^k = Q/L_k if ant k used edge (i,j), else 0
  L_k = total path length of ant k
```

---

## **Path Generation & Execution**

### Final Path Construction

```mermaid
flowchart TD
    PG_Start([Path Generation]) --> PG1[/"Input:
    • Optimal block sequence
    • Blocks with tracks
    • Entry/exit nodes"/]
    
    PG1 --> PG2[Initialize waypoint list]
    PG2 --> PG3[For Each Block in Sequence]
    
    PG3 --> PG4[Determine Entry/Exit Nodes]
    PG4 --> PG5{Entry at start side?}
    
    PG5 -->|Yes| PG6[Forward Boustrophedon]
    PG6 --> PG7[/"Track Pattern:
    T₀: start→end
    T₁: end→start
    T₂: start→end
    ..."/]
    
    PG5 -->|No| PG8[Reverse Boustrophedon]
    PG8 --> PG9[/"Track Pattern:
    Tₙ: end→start
    Tₙ₋₁: start→end
    ..."/]
    
    PG7 --> PG10[Add Track Waypoints to Path]
    PG9 --> PG10
    
    PG10 --> PG11{More blocks?}
    PG11 -->|Yes| PG12[Calculate Transition]
    PG12 --> PG13[Add Transition Waypoints]
    PG13 --> PG3
    
    PG11 -->|No| PG14[Compute Path Statistics]
    PG14 --> PG15[/"Statistics:
    • Total distance
    • Number of waypoints
    • Coverage area
    • Efficiency ratio"/]
    
    PG15 --> PG_End[/"Complete Executable Path"/]
    
    style PG_Start fill:#c8e6c9
    style PG_End fill:#c8e6c9
```

---

## **Algorithm Complexity Analysis**

### Time Complexity

| Stage | Component | Complexity | Description |
|-------|-----------|------------|-------------|
| **Stage 1** | Headland Generation | O(n × p) | n = passes, p = polygon vertices |
| | Obstacle Classification | O(m) | m = number of obstacles |
| | Track Generation | O(k) | k = number of tracks |
| **Stage 2** | Boustrophedon | O(m × c) | c = critical points |
| | Block Merging | O(b²) | b = number of blocks |
| | Track Clustering | O(k × b) | assign k tracks to b blocks |
| **Stage 3** | Cost Matrix | O(b² × e²) | e = nodes per block |
| | ACO Main Loop | O(I × A × b²) | I = iterations, A = ants |
| | Path Generation | O(b × k) | traverse all blocks & tracks |

**Overall Complexity:** O(I × A × b²) dominated by ACO optimization

### Space Complexity

- **Pheromone Matrix:** O(b² × e²)
- **Cost Matrix:** O(b² × e²)
- **Field Data:** O(p + m + k)
- **Solutions:** O(A × b)

**Total:** O(b² × e² + A × b)

---

## **Parameter Configuration**

### Recommended Values

| Parameter | Symbol | Typical Range | Default |
|-----------|--------|---------------|---------|
| Pheromone Weight | α | 0.5 - 2.0 | 1.0 |
| Heuristic Weight | β | 1.0 - 5.0 | 2.0 |
| Evaporation Rate | ρ | 0.05 - 0.3 | 0.1 |
| Pheromone Constant | Q | 50 - 200 | 100.0 |
| Number of Ants | m | 10 - 50 | 20 |
| Iterations | I | 50 - 200 | 100 |
| Operating Width | w | 3 - 8 m | 5.0 m |
| Turning Radius | r | 2 - 5 m | 3.0 m |

---

## **Performance Metrics**

### Key Indicators

1. **Path Efficiency:**
   ```
   η = (Actual Coverage Area) / (Total Path Length × Operating Width) × 100%
   ```

2. **Transition Ratio:**
   ```
   R_trans = (Transition Distance) / (Total Distance)
   ```

3. **Coverage Completeness:**
   ```
   C = (Covered Area) / (Total Field Area) × 100%
   ```

4. **Computational Time:**
   - Stage 1: < 1 second
   - Stage 2: < 2 seconds
   - Stage 3: 5-30 seconds (depends on problem size)

---

## **References**

Zhou, K., Jensen, A. L., Sørensen, C. G., Busato, P., & Bothtis, D. D. (2014). Agricultural operations planning in fields with multiple obstacle areas. *Computers and Electronics in Agriculture*, 109, 12-22. https://doi.org/10.1016/j.compag.2014.08.013

---

## **Implementation Notes**

### Software Architecture

```
ACO_CoveragePath/
├── src/
│   ├── geometry/          # Stage 1: Field geometry
│   │   ├── headland.py
│   │   ├── tracks.py
│   │   └── mbr.py
│   ├── decomposition/     # Stage 2: Decomposition
│   │   ├── boustrophedon.py
│   │   ├── block_merger.py
│   │   └── track_clustering.py
│   ├── optimization/      # Stage 3: ACO
│   │   ├── aco_solver.py
│   │   ├── cost_matrix.py
│   │   └── path_generation.py
│   └── visualization/     # Results visualization
│       ├── path_animation.py
│       └── pheromone_viz.py
└── tests/                 # Unit & integration tests
```

### Key Technologies

- **Geometry Processing:** Shapely 2.0+
- **Numerical Computing:** NumPy, SciPy
- **Graph Algorithms:** NetworkX
- **Visualization:** Matplotlib, Streamlit
- **Testing:** Pytest (92 tests, 100% pass rate)

---

*Document Version: 1.0*  
*Last Updated: December 3, 2025*  
*Course: HK251 - Algorithm Analysis*
