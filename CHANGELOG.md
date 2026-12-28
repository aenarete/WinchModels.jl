## Changelog

### Unreleased
#### Added
- support for Julia 1.14, also for the optimized build, the juliaup channel `1.14+opt`: `bin/install` accepts it,
  `Manifest-v1.14.toml.default` is its default manifest, and CI tests it on Ubuntu, with its release candidate until 1.14.0 is out.

### WinchModels v0.3.15 - 2026-12-28
#### Changed
- `[compat]` accepts KiteUtils 0.15

### WinchModels v0.3.14 - 2026-11-14
#### Changed
- `[compat]` accepts KiteUtils 0.14

### WinchModels v0.3.13 - 2026-10-29
#### Added
- `MatlabMachine`: the model of the `AsyncMachine`, implemented in Matlab (`async_machine_step.m`,
  which must be on the Matlab path) and called through the Matlab engine once per time step, in
  `update_winch_state!`. Within the time step, `calc_acceleration` uses the first order expansion
  around the reel-out speed and the tether force at the start of the step, so that the residual of
  a DAE solver does not call Matlab. Needs `using MATLAB` (package extension
  `WinchModelsMATLABExt`, weak dependency MATLAB.jl)
- keyword arguments `speed` and `force` of `update_winch_state!`, used by the `MatlabMachine` and
  ignored by the other models

### WinchModels v0.3.12 - 2026-10-10
#### Added
- `update_winch_state!(wm, set_speed; use_brake=false)`, which updates the brake state and the rate
  limited set speed once per time step, and the keyword argument `update_state=true` of
  `calc_acceleration` (all methods, including the positional one of the `AsyncMachine`); with `update_state=false`, `calc_acceleration` does not change the state of
  the winch. Simulators that call `calc_acceleration` in the residual of a DAE solver should use
  both: with `update_state=true` the brake state and the rate limit depend on the number of
  residual evaluations of the solver, which made simulations sensitive to tiny numerical
  differences (e.g. between Julia versions). The state of the speed controller of the
  `TorqueControlledMachine` is still updated on every call
#### Changed
- CI uses `actions/checkout@v7`, `julia-actions/setup-julia@v3` and `codecov/codecov-action@v7`;
  the macOS job runs natively on `aarch64` (setup-julia v3 refuses `x64` on Apple Silicon runners)

### WinchModels v0.3.11 - 2026-09-26
#### Changed
- widen the `KiteUtils` compat bound to `"0.10, 0.11, 0.12, 0.13"`; `Settings` is unchanged in
  0.13, verified by running the test suite against 0.13.0
- support Julia 1.12 and 1.13 only, as KiteUtils does: `julia` compat `"1.12, 1.13"`, CI
  tests exactly those two, `bin/install` accepts them, and `Manifest-v1.13.toml.default`
  replaces `Manifest-v1.11.toml.default`
- CI uses `actions/checkout@v6` and `actions/cache@v6` (were v4)
#### Added
- tests for `TorqueControlledMachine`, `calc_set_torque`, `smooth_sign` and the brake
  hysteresis, rate limit and above-synchronous-speed branches of `AsyncMachine`; line
  coverage of `src/` goes from 43 to 90 of 90 lines

### WinchModels v0.3.10 - 2026-08-14
#### Changed
- widen the `KiteUtils` compat bound to `"0.10, 0.11, 0.12"`; `Settings`, the only part of
  KiteUtils this package uses, is unchanged between 0.11 and 0.12
- switched `examples/` and `test/` from `ControlPlots` to `MakieControlPlots`;
  `test/plot_smooth_sign.jl` used raw PyPlot calls with no MakieControlPlots
  equivalent and was rewritten around `plot`/`savefig`
- widen the `Parameters` compat bound to `"0.12, 0.13"`; only `@with_kw`,
  `@with_kw_noshow` and `@deftype` are used, verified against 0.13.1 by running
  the test suite
- CI now tests Julia 1.11 explicitly (alongside `1` and `pre`), matching what
  `bin/install` already required; `pre` (the latest release candidate) replaces
  `nightly`, which is noisier and more prone to unrelated breakage
- dropped Julia 1.10 from the `julia` compat bound (now `"1.11, 1.12"`),
  matching `bin/install`, which already rejected it
- CI installs `xvfb`/`libgl1`/`libgl1-mesa-dri`/`libglfw3` and starts a virtual
  framebuffer on Linux runners before building/testing; a bare `ubuntu-latest`
  runner has neither the GL libraries nor a display, so precompiling GLMakie
  (pulled in by MakieControlPlots) failed without them

### WinchModels v0.3.9 - 2026-02-21
#### Added
- separate Project.toml files for `examples` and `test` folders
- the file `.markdownlint.json`

#### Changed
- not using `TestEnv` any longer
- make the examples work with the latest version of KiteUtils
- now tested also with Julia 1.12

### WinchModels v0.3.8 - 2025-26-08
#### Added
- Add KiteUtils v0.11 compat

### WinchModels v0.3.7 - 2025-09-04
#### Changed
- Update KiteUtils to v0.10

### WinchModels v0.3.6 - 2024-12-19
#### Added
- example speed_control_step which tests the step response of the asynchronous generator
- example speed_control_step_tc which tests the step response of the speed controller connected to the torque
  controlled generator

#### Changed
- add field `upwind_dir`, remove vector `v_wind_ref` from `Settings`and yaml files
- add the fields `max_acc`, `p_speed` and `i_speed` to `Settings`and yaml files;
  the `max_acc` value is now taken into account correctly for both winch models
- the torque controlled winch can now also operate with a `set_speed` value, using a PI controller

