# automated-warehouse-asp-planner
Automated warehouse planning using Answer Set Programming (Clingo)

This project implements a logic-based planning solver for an automated warehouse environment,
where multiple robots collaborate to transport shelves and fulfill orders under strict operational constraints.

The system is modeled using **Answer Set Programming (ASP)** and solved with **Clingo**,
focusing on correctness, constraint satisfaction, and plan optimization.

---

## Problem Overview
Robots operate in a grid-based warehouse to move shelves containing products to designated picking stations.
Each robot may perform at most one action per time step (e.g., move, pick up a shelf, deliver items, or put down a shelf).

The planner must ensure:
- Collision-free robot movement
- Valid shelf carrying and placement
- Compliance with highway restrictions
- Fulfillment of all orders within minimal time steps

---

## Approach
The warehouse environment is modeled as a dynamic system with time-indexed states.
Core components include:
- **State representation** for robots, shelves, products, and orders
- **Action rules** defining valid movements and interactions
- **Hard constraints** enforcing safety and operational rules
- **Optimization** using `#minimize` to reduce overall makespan

---

## Key Constraints Implemented
- **Collision avoidance**: Robots are prevented from occupying the same cell or swapping positions in consecutive time steps.
- **Single action per time step**: Each robot may perform at most one action per time step.
- **Shelf carrying rules**: Robots carrying shelves cannot move under other shelves and must place shelves only in valid cells.
- **Highway restrictions**: Shelves cannot be placed on highway cells.

---

## Project Structure

```
src/
  warehouse.lp        # Main ASP planning solver
tools/
  convert_input.lp    # Input conversion helpers
  parsing.lp          # Parsing and statistics utilities
debug/
  debug_show.lp       # Debug predicates for inspection
```


## Running the Solver
To run the planner with a given instance:

```bash
clingo src/warehouse.lp <instance.lp> -c maxT=15
```

The parameter `maxT` controls the maximum number of time steps allowed for planning.

---

## Notes
This project was originally developed as part of a graduate-level coursework and
has been adapted for public demonstration purposes.
