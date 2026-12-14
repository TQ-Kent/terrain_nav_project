# Team tasks

## Everyone, in the first two days

1. Get the code:
   `git clone --recurse-submodules -b baseline/pathfinding https://github.com/TQ-Kent/terrain_nav_project.git`
2. Follow **Setup** in [README.md](../README.md).
3. Watch one run: `ros2 launch terrain_nav_bringup bringup.launch.py scenario:=course`, then click a goal with
   **2D Goal Pose**.
4. Before changing code, read the [code guide](CODE_GUIDE.md) and the [development guide](DEVELOPMENT.md).

Only ROS 2 is needed. Unity is optional except for person 1.

## Who does what

| Person | Role | Over the project |
|---|---|---|
| 1 | Maps and simulation | Owns the scenarios and both simulators; confirms the best results in Unity; later: test and improve the adaptive safety distance |
| 2 | Global planners | Explains NavFn, Smac 2D, Smac Hybrid-A*, Theta*; compares them; later: rule for combining algorithms |
| 3 | Local controllers | Explains DWB, Regulated Pure Pursuit, MPPI, Graceful; compares them; later: rule for combining algorithms |
| 4 | Testing and data | Runs the full benchmark, makes tables and charts, writes up results; later: test and improve the adaptive safety distance |

A first version of the adaptive safety distance already exists (`adaptive.py`, not tuned, not yet shown to help).

## First week

### Person 1: maps and simulation

**Goal: one new scenario that works in both simulators.**

- [ ] Read the scenario format in [README.md](../README.md) and open each map once.
- [ ] Add one scenario (for example a U-shaped trap) in `ros2_ws/src/terrain_nav_bringup/scenarios/`, then rebuild.
- [ ] Run it in Python, then in Unity (add `--sim unity`).

**Done when:** the tests pass and the robot reaches the goal in both.

### Person 2: global planners

**Goal: a one-page explanation of the 4 planners and a first comparison.**

- [ ] For each planner: how it searches, one strength, one weakness.
- [ ] Run the comparison (36 runs):
      `python3 tools/benchmark.py --controller RPP --scenario thin wall gap --trials 3 --out results/planners.csv`
- [ ] Look at the paths in RViz and note how they differ.

**Done when:** the page and the table from `python3 tools/report.py results/planners.csv` are shared with the team.

### Person 3: local controllers

**Goal: a one-page explanation of the 4 controllers and a first comparison.**

- [ ] For each controller: how it picks a speed and turn, one strength, one weakness.
- [ ] Run the comparison (36 runs):
      `python3 tools/benchmark.py --planner Smac2D --scenario thin dense moving --trials 3 --out results/controllers.csv`
- [ ] Watch at least one failed or close run in RViz and write down why it happened.

**Done when:** the page and the table from `python3 tools/report.py results/controllers.csv` are shared with the team.

### Person 4: testing and data

**Goal: a first chart and a schedule for the full benchmark.**

- [ ] Run a small benchmark, then `python3 tools/report.py`, and learn what each column means (listed in the README).
- [ ] Write a script that charts success rate and time for each planner and controller pair from the CSV.
- [ ] Time one run, then split the full benchmark (16 pairs × 9 scenarios × 10 trials) across the 4 computers.

**Done when:** the chart script works on real results and everyone knows which runs are theirs.

## End of week 1, together (1 hour)

- Each person explains their part in 5 minutes.
- Agree on the questions for the supervisor (end of [idea.md](idea.md)).
- Start the full benchmark.
