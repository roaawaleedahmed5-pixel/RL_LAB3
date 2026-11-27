# Lab 3 – Overview of Reinforcement Learning

MATLAB / Simulink, student ID 2300124. Seed 124, slip 0.13, grid height 2.82 m.

## Structure
- `ta_files/`: supplied live script, original robot model, pretrained agent and support files.
- `shared/`: standalone helper functions, including the Task 1 Q-learning function.
- `task1_q_learning/` through `task5_sensor_noise/`: each contains its MATLAB entry file and `results/` (CSV tables, figures, MAT data and checkpoints where available).

## Run in MATLAB
Use R2024b (or a compatible later version), Simulink, Reinforcement Learning Toolbox and Deep Learning Toolbox. Open the desired `TaskN.m` in the Editor and click Run. Each file adds the shared inputs to the path and switches to its own results directory. Before switching tasks, close loaded Simulink models without saving any temporary parameter changes (`bdclose('all')`). Avoid adding older copies of the TA model to the path. Task 5 uses the exact saved Task 4 starts, so retain that file. Existing checkpoints allow completed experiments to be reused. To rerun from scratch, back up the results, then remove the relevant checkpoint files and set resume flags false where provided. Task 5 rebuilds its noisy model in its results folder. The original model remains in `ta_files/`.

## Evidence and scope
The CSV, MAT and PNG outputs for Tasks 2–5 are the original submitted experiment results. Task 1 CSVs were transcribed from the original MATLAB screenshots (rounded display precision); its screenshot evidence is retained. Task 1 now also exports fresh results on rerun. The embedded task-local helpers remain intact to preserve tested behavior; standalone shared helpers are also included for reference and reuse. Only path handling and Task 1 export were changed during organization; MATLAB was not rerun after these changes. Some MAT files may contain MATLAB-specific serialized objects. The TA live script and supplied files are credited to the course; verify redistribution permission before publishing publicly.
