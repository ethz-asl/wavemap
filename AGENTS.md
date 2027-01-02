# Wavemap agent instructions

Wavemap is a fast multi-resolution volumetric mapping library. Robots plan and avoid collisions with its maps, so silently wrong map values are worse than a slow update.

## Repository layout

- `library/cpp`: C++17 library, split into `core` (maps, integrators, queries), `io` and `pipeline`. It must not depend on ROS.
- `library/python`: `pywavemap`, the nanobind bindings for the C++ library.
- `interfaces/ros1`: ROS1 messages, conversions, server, RViz plugin and examples. Only gets bug fixes and updates for library changes.
- `interfaces/ros2`: ROS2 messages, conversions, server, RViz plugin and examples. New ROS features go here.
- `examples`, `docs` (Sphinx and Doxygen) and `tooling` (scripts, Dockerfiles and JSON schemas for configs).

## Principles

- **Keep it simple.** Prefer the smallest design that solves the problem. Only add abstractions, options, locks or dependencies when a current need requires them, and consider changing the calling code instead.
- **Explain trade-offs before asking for a decision.** For changes to public APIs or the architecture, give the pros and cons of each option and a recommendation before implementing.
- **Keep changes focused.** Report unrelated bugs you find. If asked to fix them, use separate commits.
- **Separate facts from guesses.** Reproduce a bug or read the actual error log before naming a cause. State what you didn't test.

## Build and test

Run these from the repository root:

```bash
# C++
cmake -S library/cpp -B build -DENABLE_TESTING=ON -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS="-O2 -D_GLIBCXX_ASSERTIONS"
cmake --build build --parallel "$(nproc)"
(cd build/test && ctest --output-on-failure --no-tests=error --parallel "$(nproc)")

# Python
python -m pip install -v './library/python[test]'
pytest -rAv ./library/python/

# ROS2 (in a colcon workspace with wavemap in its src directory)
colcon build --packages-up-to wavemap_all --cmake-args -DCMAKE_BUILD_TYPE=Release -DDCHECK_ALWAYS_ON=ON
colcon test --packages-up-to wavemap_all && colcon test-result --verbose

# Linters and formatters (stage new files first)
pre-commit run --all-files
```

- The test option is `ENABLE_TESTING`, not `BUILD_TESTING`. Run `ctest` in `build/test`; it finds no tests in `build`.
- The C++ command above enables wavemap's `DCHECK`s and the assertions in Eigen and the standard library. Keep `-O2`, since the tests take over 10 minutes without it.
- Measure performance in a separate Release build, which skips these checks. Release is the default build type.
- Use `-DUSE_ASAN=ON`, `-DUSE_UBSAN=ON` or `-DUSE_TSAN=ON`, each in its own directory such as `build/asan`, for changes to memory handling, arithmetic or threading.
- Binaries target the build machine's CPU (`-march=native`). For Valgrind or other machines, set `-DUSE_MARCH=x86-64-v3`.
- The ROS2 packages are enabled by default. To work with the ROS1 packages instead, run `mv interfaces/ros1/CATKIN_IGNORE interfaces/ros2/`. Don't commit this change.
- For ROS1 changes, run `tooling/scripts/build_and_test_all.sh` in a catkin workspace. It doesn't cover the Python bindings.
- The hooks need `pre-commit` 3.2 or newer.

## C++ conventions

Follow the [Google C++ style guide](https://google.github.io/styleguide/cppguide.html) and the surrounding code. Let `pre-commit` handle formatting. The rules below cover where wavemap differs from the guide or is more specific.

### Naming

- **Functions use `camelCase`**, not Google's `PascalCase`: `getCellValue()`, `forEachLeaf()`.
- As in Google's guide, types use `PascalCase`, variables and public struct members `snake_case`, private and protected class members `snake_case_`, and constants and enum values `kPascalCase`.
- End template type parameters in `T`, as in `ConfigDerivedT`. Use lowercase for value parameters, as in `int dim`.
- Prefix geometric variables with their frame, as in `W_start_point` or `C_cell_center`. `T_W_C` transforms points from frame `C` to frame `W`.
- Give the unit or space in the name when it isn't obvious, as in `min_log_odds` or `cell_width_inv`.

### Types and functions

- Use `FloatingPoint` (`float`) with `f` literals, and the existing `Index3D`, `OctreeIndex` and `Point3D` types.
- Convert between points, indices and node indices with the `convert::` functions, not with new arithmetic.
- Make variables, member functions and config members `const` where possible, and single-argument constructors `explicit`.
- Write out types that help the reader, such as `FloatingPoint` or `OctreeIndex`. Use `auto` for iterators, factories and structured bindings.
- Don't store Eigen expressions in `auto` variables. They can refer to temporaries that no longer exist.
- Prefer return values over output parameters. Where an output parameter is needed, pass it by reference.
- Express ownership with `std::unique_ptr` or `std::shared_ptr`. Raw pointers don't own anything and may be null.

### Files and comments

- Use `.h` and `.cc` files with include guards such as `WAVEMAP_CORE_MAP_MAP_BASE_H_`.
- Put longer inline and template definitions in `impl/<name>_inl.h`, included at the end of the header.
- Include what you use. Don't rely on headers that another dependency happens to include.
- Document public APIs with Doxygen: `/** ... */` for classes and functions, `//!` for members. Include units.
- Use `//` comments to explain why, not what. Mark surprising behavior with `// NOTE:`.
- Log with `WAVEMAP_LOG(Warning) << ...` from `wavemap/core/utils/logging.h`.

### Error handling

- Use `CHECK` and `DCHECK` only for internal invariants. They abort the program, including the user's Python interpreter or ROS node.
- Validate files, configs, messages and Python arguments. On failure, log an error and return `nullptr`, `false` or an empty `std::optional`, like the existing code.
- We plan to replace all `CHECK`s with `tl::expected` return values. Don't rename the `CHECK` macros or build new infrastructure around them.
- Never throw exceptions.

### Configs

- Configs derive from `ConfigBase<MyConfig, N>` and implement `isValid`. `N` must match the number of members in `DECLARE_CONFIG_MEMBERS(MyConfig, first_member, second_member);` in the `.cc` file.
- When adding a value to a `TypeSelector` enum, also add its name to `names`, in the same order.

## Python conventions

- Follow the [Google Python style guide](https://google.github.io/styleguide/pyguide.html) and the surrounding code. Let `pre-commit` handle formatting.
- Document bindings with Sphinx fields (`:param name:`), like the existing ones.
- Add type annotations to new public functions and non-trivial helpers.
- Stay compatible with Python 3.8.

## Correctness pitfalls

These have caused real bugs in wavemap:

- **A coarse node stores the average of its children, not a bound.** Never skip or prune a subtree because its average is saturated: it can still contain an obstacle.
- **Near-copies share bugs.** `HashedWaveletOctree` and `HashedChunkedWaveletOctree` have parallel maps, integrators and serializers. When fixing one, check the others.
- **Projections are only well-behaved in front of the sensor.** Handle points near or behind the camera plane, and check the range before casting `float` to `int`.
- **Early stopping must respect range limits.** Consider surfaces beyond `max_range` and boxes close to the sensor.
- **Unknown, free and unallocated are different.** State which one a function returns for unobserved space.

## Tests

Test what is likely to go wrong in practice: implementation mistakes, later changes and extensions, and misuse by users. Skip trivial getters and tests that only raise coverage.

### What to test

- **Bug fixes:** add a regression test with the smallest input that reproduces the bug, and confirm that it fails without the fix.
- **New features:** test each behavior the API promises, including defaults, limits, unknown space and failure cases.
- **Refactoring and optimizations:** if the code has no tests, first add tests that capture its current behavior.
- **User input:** check that invalid configs, missing or corrupt map files, empty or non-finite measurements and wrongly shaped NumPy arrays fail cleanly instead of crashing.
- **Edge cases:** cover negative indices, block boundaries, diagonal rays, saturated maps and repeated updates where relevant.

### How to test

- Test through the public API, so that tests survive refactoring. Give each test one clear purpose and a name that states it.
- Compare optimized code with a simple reference, such as a dense grid or the fixed-resolution integrator. Don't compute expected values with the code under test.
- Otherwise, check properties that must always hold: saving and loading preserves the map, pruning doesn't change values, and batched queries match single ones.
- Make sure tests can fail. Check that they reach the relevant code and that updates and maps aren't empty or all zero.
- Keep tests deterministic and fast, since CI also runs them under Valgrind and sanitizers. Use fixed random seeds, print the failing input, and don't rely on exact timing.
- Base tolerances on the expected error, such as `termination_update_error`, not on what makes the test pass.
- Run shared map behavior against all map types with typed tests, as in `test_map.cc`.
- Reuse `FixtureBase`, `ConfigGenerator` and `GeometryGenerator` from `library/cpp/test/include/wavemap/test`.
- Don't disable, loosen or delete a test to make it pass. Explain the failure instead.

## Performance

For changes to integrators, map data structures, queries or serialization:

- Compare before and after in Release mode, on the same machine and with the same inputs.
- Report the numbers, the CPU and the command. If you couldn't measure, say so explicitly.
- Don't trade correctness for speed without approval.
- `-DENABLE_BENCHMARKING=ON` currently fails to configure, because `library/cpp/benchmark/CMakeLists.txt` has wrong source paths and never finds Google Benchmark. Until that's fixed, use a small timing program and include it in your report.

## Files that change together

For docs and examples, see the next section.

| Change | Also update |
|---|---|
| New `.cc` file or test | The explicit source list in the nearest `CMakeLists.txt` |
| New or changed config option | `tooling/schemas/wavemap` and affected configs in `interfaces/ros2/wavemap_ros/config` and `interfaces/ros1/wavemap_ros/config` |
| New map type | Factory, `io` streaming, ROS messages and conversions, RViz plugin, Python bindings and `ConfigGenerator` |
| Python API | `library/python/src`, `library/python/src/pywavemap/__init__.py` and Python tests |
| Dependency | `library/cpp/cmake`, `package.xml` files, `tooling/docker` and CI workflows |

When replacing or removing an API, search the whole repository for uses, including `examples`, `docs` and `interfaces`.

## Documentation and examples

Update the docs and examples in the same pull request as the code. Outdated instructions are bugs.

| Change | Check |
|---|---|
| C++ API | Doxygen comments, `docs/pages/tutorials/cpp.rst` and `examples/cpp` |
| Python API | Docstrings in `library/python/src`, `docs/python_api/index.rst`, `docs/pages/tutorials/python.rst` and `examples/python` |
| ROS2 messages, topics, services or launch files | `docs/pages/tutorials/ros2.rst` and `interfaces/ros2/wavemap_examples_ros2` |
| ROS1 topics, services, launch files or messages | `docs/pages/tutorials/ros1.rst`, `docs/pages/demos.rst` and `interfaces/ros1/wavemap_examples_ros1` |
| Config option or default value | `//!` comments on the config's members and `docs/pages/parameters` |
| Dependencies, build options or supported platforms | `docs/pages/installation`, `tooling/docker` and `README.md` |

- The tutorials include the files in `examples` directly. Edit the example, not a copy, and add new examples to the tutorial page.
- The parameter pages and C++ API reference are generated from Doxygen comments, so write those comments for users.
- CI doesn't build the C++ examples or run the Python ones, so check them yourself. Build the C++ examples with `cmake -S examples/cpp -B build/examples -DCMAKE_BUILD_TYPE=Release` and `cmake --build build/examples --parallel "$(nproc)"`.
- Preview larger changes with `tooling/scripts/preview_docs.sh`. It needs Doxygen, `docs/requirements.txt` and an installed `pywavemap`.
- If no docs need to change, say so in a PR comment.

## Compatibility and roadmap

- Breaking API changes are acceptable when they make wavemap simpler, but they ship in the next breaking release. Flag them and include a before-and-after migration example.
- Treat changes to the `.wvmp` file format as breaking, and ask first.
- We're reducing the number of dependencies. Ask before adding one.
- New ROS features are ROS2 only. Once ROS1 support gets in the way of an improvement to the library, we'll tag the last release that supports it and remove `interfaces/ros1`.
- Keep reusable logic in `library/cpp`, and keep ROS code thin. Don't share ROS code between the ROS1 and ROS2 interfaces.

## Git, pull requests and CI

- Never commit directly to `main`. Name branches `feature/<snake_case>`.
- Write commit subjects in the imperative, such as "Fix rounding of negative indices".
- Fill in `.github/pull_request_template.md` and delete its hints. The title and description become the commit message once merged to `main`, so keep them short and put notes for reviewers in PR comments.
- Don't edit changelogs or version numbers. `tooling/scripts/prepare_release.py` updates them at release time.
- Pin GitHub Actions to a full commit SHA with a version comment, and give jobs the least permissions they need.
- Branch protection matches CI job names. Point out any renamed job so a maintainer can update the required checks.
- CI for pull requests from forks needs a maintainer's approval. This is intentional, for security.

## Before you finish

1. Build and run the tests for every interface you changed (C++, Python, ROS1, ROS2).
1. Run `pre-commit` and fix what it reports.
1. Update the affected docs and examples.
1. Reread the diff and remove unrelated changes and unneeded complexity.
1. Summarize what changed, what you tested, what you couldn't test and any remaining risks.
