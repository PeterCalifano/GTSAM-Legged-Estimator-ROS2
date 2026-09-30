# AGENTS.md

## Superpowers usage

Use Superpowers selectively. Prefer the lightest workflow appropriate for the task. Simple,
unitary, direct tasks can be carried out without any loaded skill.

- **Simple/local changes:** work directly. Inspect --> edit --> test --> verify. Do not invoke
  Superpowers unnecessarily.
- **Normal features/refactors:** use only relevant skills when they add value, especially
  testing, debugging, and verification.
- **Complex, ambiguous, architectural, or high-risk work:** use the full relevant Superpowers
  workflow, including design/planning before implementation when appropriate.
- **Unknown-cause bugs:** use systematic debugging before proposing fixes.
- **Verification:** always verify implementation work when technically possible. Run relevant
  tests/builds/checks and inspect the final diff.
- **TDD:** use when tests provide a meaningful specification; do not force it for
  trivial/mechanical changes.
- **Subagents:** use only for meaningfully independent or parallelizable work. Avoid unnecessary
  context duplication.
- **Worktrees:** use only when isolation or parallel work provides a concrete benefit.
- Escalate to a heavier workflow if inspection reveals unexpected complexity; simplify if the
  task proves straightforward.
- Do not create commits, push, or open PRs unless explicitly requested.

Optional user overrides:

- `SP:off` - no Superpowers.
- `SP:auto` - choose automatically (default).
- `SP:focused` - only directly relevant skills.
- `SP:full` - full relevant workflow.
- `SP:debug` - systematic debugging.
- `SP:plan` - investigate and plan only; do not implement.

Superpowers should improve engineering quality, not add process for its own sake. Avoid redundant
skill calls, repeated exploration, unnecessary planning, and unnecessary subagents.

This file provides guidance to Codex when working with code in this repository.

This file is the root source of truth for repository guidance. `CLAUDE.md`
links here instead of duplicating these rules. The nested `lib/wrap/` directory
has its own agent guidance for gtwrap and should be treated as a separate scope.

## Context Preservation

- Before compaction, write the current task context and verification state to
  `CONTEXT.md`.
- After auto-compaction, reread `AGENTS.md` and `CONTEXT.md` before restarting.
- Keep `CONTEXT.md` factual: active task, source-of-truth plan if any, completed
  stages, verification already run, known blockers, and next command.

## CMake and Derived-Project Test Policy

`gtsam-space-nav` is a derived native library, not the owner of
`cpp_cuda_template_project` conformance. Do not copy template-development
verifiers such as `VerifyTemplateProject*` into this repository, and do not
recursively configure and rebuild this project inside its ordinary CTest suite.

For build-system changes:

- validate CMake options, feature matrices, installation, packaging, wrappers,
  and overlays through the real target-owned entry points;
- use disposable acceptance fixtures while implementing generic template
  behavior, then remove those fixtures before handoff;
- add a permanent CMake-script test only when it is lightweight, target-owned,
  non-recursive, and protects behavior that belongs to this library;
- keep the ROS 2 shim free of parent-level or package-local smoke tests. Native
  CTest owns product verification.

## Project Overview

`gtsam-space-nav` is the C++20 native library and public CMake package that
extends GTSAM with space-navigation factors, dynamics propagation, and utilities
for spacecraft state estimation. The `gtsam_spaceNav` identifier remains in use
for generated wrapper/project names.

Required dependencies: Eigen3 >= 3.4, GTSAM >= 4.0.

Optional dependencies: GTSAM_UNSTABLE, Pangolin, Doxygen, CUDA/OptiX,
Python 3.12, MATLAB R2023b+.

Core source areas:

| Module | Path | Purpose |
|---|---|---|
| `dynamics` | `src/dynamics/` | Orbital dynamics models, state propagation, integration |
| `kinematics` | `src/kinematics/` | Attitude kinematics factors |
| `measurements` | `src/measurements/` | Measurement factors |
| `nonlinear` | `src/nonlinear/` | GTSAM extensions |
| `simulation_utils` | `src/simulation_utils/` | Attitude simulation and math utilities |

The dynamics module has both a runtime stack based on `CDynObject`/`CDynamics`
and a typed C++20 stack under `src/dynamics/typed/` using concepts and fixed-size
Eigen types. Keep runtime and typed contracts explicit when changing dynamics
behavior.

## Build Commands

Use `build_lib.sh` for normal local builds:

```bash
# Default RelWithDebInfo build into ./build, then run tests
./build_lib.sh

# Debug build with Ninja and 8 requested jobs
./build_lib.sh -t debug -j 8 -N

# Release build, run tests, then install
./build_lib.sh -B out/release -t release -i

# Build only from an existing configured tree
./build_lib.sh -r

# Build without running tests
./build_lib.sh --skip-tests

# Pass extra CMake defines
./build_lib.sh -D SOME_VAR=ON

# Clean build from scratch
./build_lib.sh --clean
```

Direct CMake is acceptable when it is more precise for diagnosis:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

## Build Cleanup and Wrapper Packaging Safety

- `build_lib.sh --clean` may remove only a conventional in-repository build
  path. An existing target must contain a `CMakeCache.txt` whose
  `CMAKE_HOME_DIRECTORY` resolves to this exact checkout.
- Do not weaken clean-path or cache-ownership validation for unusual build
  layouts; use a non-clean configure or remove the directory separately after
  independent review.
- Generated Python wheels and CMake Python installs must co-locate declared
  project-owned shared runtimes and use loader-relative runtime paths.
- `_wrapper_build.py` is build-tree-only metadata and must not be installed or
  included in a wheel.
- Keep CMake Python install destinations relative to `CMAKE_INSTALL_PREFIX`;
  pip owns installation into an active environment.
- Wrapper checkout updates, submodule initialization, and submodule creation
  are explicit maintenance operations. Ordinary configure and build commands
  must not move `lib/wrap` or change the parent repository gitlink.

## ROS 2 Core Overlay

- `ros2/gtsam_spacenav` is a build/install shim for the existing C++ library,
  not a functional ROS package. Do not add messages, services, nodes, launch
  files, or package-local smoke tests unless the project scope explicitly
  changes.
- Use `GTSAM_LOCAL_INSTALL_DIR=/path/to/gtsam/install ./build_ros2.sh --clean`
  for the optional colcon build. It must use the pinned custom
  `gtsam_PeterCdev`; do not replace it with `ros-jazzy-gtsam`.
- Keep `build_lib.sh` and the native CMake build ROS-free. Native CTest owns
  product verification; the overlay validates only build/install integration.
- Keep ROS outputs scoped to `ros2/build`, `ros2/install`, and `ros2/log`.

## Running Tests

- Tests use Catch2 v3 and are discovered from files named `test*.cpp`.
- ROS 2 package-level tests may use GoogleTest through `ament_cmake_gtest`; retain Catch2 v3
  for native CTest targets.
- Prefer the narrowest meaningful target or CTest regex while developing.
- Use full `ctest --test-dir build --output-on-failure` before claiming a
  behavior-wide C++ change is complete.
- Always run `git diff --check` before handoff.

Useful commands:

```bash
# Fast developer/CI tier
ctest --test-dir build --label-exclude slow --output-on-failure

# Slow integrated validations only
ctest --test-dir build --label-regex slow --output-on-failure

# Complete validation
ctest --test-dir build --output-on-failure
ctest --test-dir build -R "dynamics" --output-on-failure
./build/tests/dynamics/testCPropagator "[dynamics]"
```

Integrated tests carry `integrated-fast` or `integrated-slow` labels. CI runs
the full suite for release tags and pull requests targeting `main` or
`develop`; ordinary branch pushes use the fast tier. Manual dispatch supports
both tiers, including from `main` and `develop`.

Benchmarks live in `tests/benchmarks/` and are run directly, not through CTest.
Profiling support is opt-in through `./build_lib.sh --profile` or
`-DENABLE_PROFILING=ON`; tcmalloc is separate and remains off unless explicitly
enabled.

## Agent Workflow

- Read the owning source, tests, CMake, and docs before editing.
- Keep edits scoped to the requested behavior. Do not refactor unrelated code.
- Do not revert user changes. If unrelated dirty files exist, leave them alone.
- Do not commit unless explicitly asked.
- For review requests, lead with concrete findings tied to files and lines.
- For implementation requests, implement and verify rather than stopping at a
  proposal.
- Generated wrappers, Doxygen HTML/XML, and build outputs should not be edited
  by hand. Regenerate them only when the source change requires it.

## Repository Tailoring Authority

- Treat template repositories as semantic contract donors, never as file-copy
  baselines. Preserve this repository's project identity, dependency graph,
  public APIs, feature defaults, wrappers, ROS boundary, tests, workflows,
  presets, containers, and documentation ownership.
- Do not introduce or restore a dependency, helper, option, test, workflow,
  integration, or automation merely because a donor template contains it.
  Existing repository tailoring and intentional removals are authoritative.
- Classify donor changes as adopt, adapt, already present, or skip. Validate
  adopted mechanics through target-owned behavior without copying donor
  placeholders, generic workflow templates, or `VerifyTemplateProject*` tests.

## Language-Agnostic Software Engineering Standards

- Follow the owning component's established conventions and keep each change
  within the smallest coherent scope that satisfies the requested behavior.
- Prefer small, cohesive functions and classes with explicit contracts. Add an
  abstraction only when it clarifies ownership, reuse, or a stable interface.
- Use descriptive names and one authoritative source for each policy or piece
  of state. Avoid hidden coupling and duplicated decision logic.
- Validate external inputs at system boundaries and report actionable failures.
  Do not silently fall back to behavior that changes an advertised contract.
- Test observable behavior, invariants, and failure modes rather than internal
  implementation details or tunable defaults.
- During review and optimization, actively seek behavior-preserving ways to
  reduce complexity and improve performance, maintainability, readability, and
  implementation clarity. Simplify unnecessary nested loops, helper functions,
  conditional branches, indirection, and abstractions that enforce no useful
  contract.
- Keep refactoring inside the reviewed scope and preserve public behavior unless
  a contract change is explicitly requested. Make performance optimization
  evidence-driven through profiling, measurement, or algorithmic analysis, and
  document any tradeoff that increases complexity.
- Use 100 columns as a soft limit. Keep assignments and function calls on one
  line when readable; otherwise wrap at semantic boundaries and align
  continuation lines with the expression they continue.
- Treat newlines as logical separators. Keep statements implementing the same
  small step together and put a blank line between distinct steps.
- Introduce each non-obvious logical block with a concise purpose-, rationale-,
  or invariant-oriented comment. Do not translate individual statements into
  prose.

## Change Review Quality Gate

Apply this gate to every consolidation stage before staging. Review correctness,
unnecessary complexity, computational cost, formatting, and readability together.
Use the `no-ai-slop` skill when reviewing comments and documentation. Keep concrete
contracts and rationale; remove filler and comments that repeat the code. Separate
distinct steps with blank lines without splitting related expressions mechanically.
Report measured performance separately from improvements inferred from the code.

Before handing changes to the user for commit review, inspect the complete
working-tree diff and untracked-file list. If the index contains changes, also
inspect `git diff --cached`. This review does not authorize staging, committing,
or rewriting unrelated code.

For every new or substantially modified source file in the requested scope:

- Keep file/module-level and public API documentation consistent with the
  language conventions below and with established neighboring files.
- Group related statements into focused blocks and introduce non-obvious blocks
  with concise purpose-, invariant-, or contract-oriented comments.
- Preserve useful existing comments unless the change makes them incorrect.
- Review the complete resulting file as a reader will receive it, not only the
  edited lines.

Limit cleanup to the requested change. Before handoff, summarize any
documentation or readability cleanup performed during this gate.

## Python Conventions

- Use Python >= 3.12.
- Follow PEP 8 and PEP 257 except where the established repository naming rules
  below deliberately differ. Use Google-style module, class, method, and
  function docstrings with arguments, returns, raised exceptions, important
  invariants, and examples where applicable.
- Matplotlib is the default plotting backend. Use PIL or OpenCV for image work.
- Prefer seaborn for statistics-like plots.
- Use PyTorch for machine-learning applications, supported by sklearn.
- Add precise annotations to every function and method signature, class
  attribute, and dataclass field. Keep code suitable for static checking and
  isolate or justify unavoidable `Any` boundaries.
- Prefer dataclasses over dicts for structured data.
- Prefer enums over `Literal` when there are more than two entries.
- ONNX export compatibility is generally required.
- Top-level functions start with a capital letter and use snake_case words when
  a multi-word name is needed. Class names start with a capital letter.
- Class methods start lowercase. Non-public methods start with `_`.
- Local-scope variables end with `_`.
- New classes or functions must include a runnable example with output.

## C++/CUDA Conventions

- C++17 and C++20 are the core standards; this project exports C++20 through
  CMake.
- CUDA support mainly targets CUDA > 12.6.
- Use Doxygen file headers and Doxygen documentation for public classes,
  functions, and methods. Cover parameters, return values, template parameters,
  exceptions, ownership, and invariants where applicable.
- Prefer concepts over SFINAE.
- Prefer classes over structs for new project-domain types unless the existing
  local pattern is a simple aggregate.
- Check nearby files before naming new APIs. Preserve existing module naming,
  namespace, factor, and test conventions.
- Unit tests use Catch2. Prefer existing `test_utils` matrix helpers, Catch2
  matchers, and `REQUIRE_JACOBIAN_VALIDATION` where relevant.

## C++ Quality Practices

Use Jason Turner's C++ Best Practices as a bias, adapted to this codebase rather
than as a wholesale style replacement:

- Compile cleanly with the repository warning set. Use `WARNINGS_ARE_ERRORS=ON`
  only when it is useful for the current check.
- Use sanitizers for lifetime, ownership, memory, and undefined-behavior risk:
  configure with a Debug or test build and `-DSANITIZE_BUILD=ON`.
- Treat static-analysis tools such as `clang-tidy` and `cppcheck` as recommended
  optional gates unless a root config is added. Do not invent required checks
  that the repo does not configure.
- Prefer RAII and value semantics. Use smart pointers only when ownership or
  polymorphism requires them.
- Follow the Rule of Zero when possible. If a class owns a resource, make copy
  and move behavior explicit.
- Mark single-argument constructors `explicit`.
- Mark overrides with `override`; avoid redundant `virtual` on overrides.
- Use `nullptr`, braced initialization, scoped enums, and C++ casts.
- Keep const-correctness visible in interfaces and local variables.
- Avoid side effects in `assert`, broad macros, and `using namespace` in headers.
- Prefer clear standard algorithms and range-based loops, but keep direct loops
  when they are clearer for Eigen/GTSAM numeric kernels.
- Avoid unclear boolean-parameter APIs for new public interfaces; use config
  types or enums when the call site would otherwise be ambiguous.
- Preserve compact grouped formatting when related call arguments or arithmetic
  terms remain readable on one continuation line. Wrap at semantic expression
  boundaries rather than mechanically placing every argument on its own line.
- In multiline declarations, definitions, and calls, keep the first argument
  beside the function name when practical and align later arguments with it.
- Follow surrounding hand-formatted style and preserve whitespace separating
  functional blocks. Do not broadly autoformat staged or user-owned code.

## Commit and Staged-Review Workflow

### Commit-message style

- Do not use Conventional Commits prefixes such as `feat:`, `fix:`, or
  `docs:`.
- Write an imperative, sentence-case subject with no trailing period. Aim for
  approximately 50-70 characters when the change fits clearly in that range.
- A short parenthetical scope may follow the subject when useful, for example
  `Constrain cleanup to owned build trees (build_lib.sh)`.
- Use `[MAJOR]` only for a significant capability, architecture, or broad
  contract change; `[BUGFIX]` for a correctness defect or regression; and
  `[HOTFIX]` for an urgent narrow correction. Use no tag for routine work.
- When a body is useful, use imperative `-` bullets with one blank line between
  bullets, no terminal periods, and aligned wrapped continuation lines.
- Describe intent, design decisions, and behavioral consequences rather than a
  file list. Never add `Co-Authored-By` or other AI-attribution trailers.

### Authorization and review sequence

1. Never create or amend a commit unless the user explicitly instructs the
   agent to commit. Implementing, finishing, staging, continuing, or replying
   `next` does not grant commit permission.
2. Treat commit, tag, and push authorization independently.
3. Inspect the worktree and index before preparing a batch. Preserve and report
   unrelated staged or unstaged work; never reset, overwrite, or absorb it.
4. Partition completed work into coherent functional batches with directly
   dependent tests and documentation. Avoid micro-batches. A clearly labelled
   mixed batch is acceptable only for a few small miscellaneous changes that do
   not justify separate review units.
5. Before staging, review the complete candidate diff for correctness, scope,
   formatting, comments, documentation, and unnecessary complexity. Run
   proportionate tests and static checks.
6. Stage only the reviewed batch with an explicit path or hunk allowlist.
   Inspect all of `git diff --cached` and run `git diff --cached --check`.
7. Report staged paths, purpose, verification, caveats, exclusions, and the
   exact proposed commit subject and body. Stop for user review without
   preparing another batch.
8. Advance only after the user replies with the exact keyword `next`. Interpret
   it as permission to prepare the following batch, never to commit the current
   batch.
9. Before advancing, confirm the previous batch is no longer staged. If the
   index remains populated, stop and request a separate commit/clear action.
10. If the user explicitly requests `commit and next`, commit the approved batch
    with the reviewed message, verify the index is clear, and only then prepare
    the following batch.

References:

- `https://github.com/cpp-best-practices/cppbestpractices`
- `https://github.com/cpp-best-practices/cmake_template`

## MATLAB Conventions

- Use MATLAB classes when stateful implementation is justified. Prefer functions
  when they are simpler or more efficient.
- Use `self` instead of `obj`.
- Variable names must encode datatype because MATLAB does not:
  - `d` for double, `f` for float, `b` for bool.
  - `str` for struct, not for strings.
  - `char` for strings and chars.
  - `ui8`, `i8`, and analogous prefixes for integer widths.
  - `obj` prefix for objects, `cell` for cells, `table` for tables, `bus_` for
    Simulink buses.
- Names are PascalCase including the prefix, for example `ui8MyVariable`.
- Function names and static class methods start with a capital letter.
- Local function names end with `_`.
- Names must be explicit; short names are allowed only for very local temporary
  variables, preferably with `Tmp` in the name.
- Never nest function definitions inside other functions. Use local functions at
  the end of the file only when they are not reused elsewhere.
- Algorithmic MATLAB code should be codegen-safe when practical, especially if a
  codegen directive is present. In that case, keep names within 31 characters.
- Always use `arguments`/`end` blocks for inputs and outputs.

Use this function documentation template:

```matlab
%% SIGNATURE
%
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% DD/MM/YYYY  Pietro Califano     First prototype.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
%
% -------------------------------------------------------------------------------------------------------------

%% Function code
```
