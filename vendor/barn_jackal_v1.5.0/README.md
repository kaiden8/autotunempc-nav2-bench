# Vendored Clearpath Jackal Nav2 Plugin (`v1.5.0`, Engine `70b0d17`)

This directory contains the frozen, source-inspectable `v1.5.0` (`70b0d17`) C++20 Nav2 controller export used to run the 400 locked Gazebo Harmonic trials (250 dynamic + 150 official BARN worlds) in this repository.

## License Boundary

Unlike the rest of `autotunempc-nav2-bench` (Apache-2.0), files under `vendor/barn_jackal_v1.5.0/` are governed strictly by [`autotunempc_cpp_controller/LICENSE-EVALUATION.txt`](autotunempc_cpp_controller/LICENSE-EVALUATION.txt):

- **Permitted:** Inspecting the generated C++20/C99 code, building inside Docker, and reproducing or auditing the Clearpath Jackal benchmarks.
- **Not permitted:** Commercial deployment, fleet production use, or redistribution of derived controllers without an Indie R&D (`LICENSE-INDIE-RD.txt`) or Commercial (`LICENSE-COMMERCIAL.txt`) export license.

## Why This Export Is Plant-Locked

While bounds, margins, and live obstacles stay runtime-configurable in YAML, the compiled `acados` C99 solver in this directory has Clearpath Jackal's specific `icr_skid_steer` dynamics, `0.50 m/s` benchmark operating envelope, `±0.254 × ±0.216 m` footprint geometry, `N = 30` (`dt = 0.05 s`) horizon, and base `Q/R` matrices baked into its generated expressions. Adapting it to a different wheelbase, steering geometry, actuator lag, or speed range requires regenerating the solver from your chassis parameters.

To fit your own robot's dynamics and export a custom zero-allocation C++20 Nav2 plugin:
1. Test your plant interactively in the browser sandbox: https://autotunempc.com/try
2. Record a 60-second teleop rosbag and convert it with `tools/rosbag_to_sysid_csv.py` in [`autotunempc-examples`](https://github.com/kaiden8/autotunempc-examples) for SysID + custom codegen.
