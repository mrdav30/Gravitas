# Contributing to Gravitas

## Report an issue

Open a [GitHub issue](https://github.com/mrdav30/Gravitas/issues) with the
Gravitas version, package profile, runtime, expected result, and smallest
reproducer. For simulation bugs, include the starting state, ordered inputs, and
the first frame that diverges. Discuss substantial API or physics changes before
implementation. Report vulnerabilities through [SECURITY.md](SECURITY.md).

## Find the code and tests

Start at [GravitasWorldContext](src/Gravitas/Runtime/GravitasWorldContext.cs)
for step order. For a specific behavior, follow the service or body that owns
it. `Both` runs the two native paths independently. For interactions between
dimensions, follow the Mixed path.

| Task                                          | Start here                                                                                                                                                        | Related tests                                                                                                                                                                                         |
| --------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Change body motion or collider membership     | [2D bodies](src/Gravitas/Core/2D/Bodies) · [3D bodies](src/Gravitas/Core/3D/Bodies)                                                                               | [Physics2D](tests/Gravitas.Tests/Physics2D) · [Core](tests/Gravitas.Tests/Core)                                                                                                                       |
| Trace a fast body through a step              | [2D CCD](src/Gravitas/Core/2D/Bodies/ContinuousCollision) · [3D CCD](src/Gravitas/Core/3D/Bodies/ContinuousCollision)                                             | [2D](tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.cs) · [3D](tests/Gravitas.Tests/CollisionHandling/ContinuousCollisionDetectionTests.cs)                                                |
| Follow a collision from detection to response | [Detection](src/Gravitas/CollisionHandling/Detection) · [Contacts](src/Gravitas/CollisionHandling/Contacts) · [Response](src/Gravitas/CollisionHandling/Response) | [Collision handling](tests/Gravitas.Tests/CollisionHandling)                                                                                                                                          |
| Trace a cross-dimensional contact             | [Mixed service](src/Gravitas/Core/Mixed) · [Mixed detection](src/Gravitas/CollisionHandling/Detection/Mixed)                                                      | [Mixed dimensions](tests/Gravitas.Tests/MixedDimensions)                                                                                                                                              |
| Investigate a query result                    | [2D](src/Gravitas/Queries/2D) · [3D](src/Gravitas/Queries/3D) · [Mixed](src/Gravitas/Queries/Mixed)                                                               | [2D batches](tests/Gravitas.Tests/Physics2D/Physics2DBatchQueryTests.cs) · [3D queries](tests/Gravitas.Tests/Queries) · [Mixed batches](tests/Gravitas.Tests/MixedDimensions/MixedBatchQueryTests.cs) |
| Diagnose a checkpoint or replay divergence    | [Recording and hashing](docs/site/guides/SERIALIZATION.md#source-map) · [Replay ordering](src/Gravitas/Determinism)                                               | [Serialization](tests/Gravitas.Tests/Serialization) · [Determinism](tests/Gravitas.Tests/Determinism)                                                                                                 |

For example, if `TryAddCompoundPart` reports a blocker, start in
[SolidBody2D.CompoundEditing.cs](src/Gravitas/Core/2D/Bodies/SolidBody2D.CompoundEditing.cs)
or
[SolidBody.CompoundEditing.cs](src/Gravitas/Core/3D/Bodies/SolidBody.CompoundEditing.cs).
Follow `FindColliderReconfigurationBlocker` into the same body's
`ColliderReconfiguration.cs` partial. For a blocker in the other dimension,
continue to the
[Mixed clearance checks](src/Gravitas/Core/Mixed/GravitasMixedCollisionService.ColliderReconfiguration.cs)
and
[Mixed clearance tests](tests/Gravitas.Tests/MixedDimensions/MixedCompoundClearanceTests.cs).

See the [repository map](AGENTS.md#repository-map) for other subsystems and the
[file organization guidance](AGENTS.md#file-organization-and-navigation) when
deciding where a change belongs.

## Set up, build, and test

Install the .NET SDK selected by [global.json](global.json) and the .NET 10
runtime. From the repository root, build and test with the published dependency
packages.

```bash
dotnet build Gravitas.slnx -c Release
dotnet test Gravitas.slnx -c Release --no-build
dotnet build Gravitas.slnx -c ReleaseLean
dotnet test Gravitas.slnx -c ReleaseLean --no-build
```

Run [coordinated source validation](docs/RELEASING.md#validate-the-candidate)
when changing a dependency alongside Gravitas.

### Build with local LSF sources

With the sibling checkouts beside Gravitas, run a serialized source build from
the repository root.

```bash
dotnet build Gravitas.slnx -c Debug -p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true -m:1 -p:BuildInParallel=false
```

When switching between `Release` and `ReleaseLean`, let the build restore each
profile. Reusing a Lean restore for Standard can leave MemoryPack references
missing in sibling projects. For a separate restore, use the same configuration
and source properties as the build. Keep other builds of those same sibling
checkouts idle while this command runs because they share project output
directories.

### Coverage gate

Gravitas requires 100% reported line, branch, and executable-method coverage in
both profiles. Run the unit test project and check the raw Cobertura results
from a fresh directory.

```powershell
dotnet test tests/Gravitas.Tests/Gravitas.Tests.csproj -c Release --collect:"XPlat Code Coverage" --settings tests/Gravitas.Tests/coverlet.runsettings --results-directory artifacts/coverage/Release -- RunConfiguration.TreatNoTestsAsError=true
./.assets/scripts/assert-full-coverage.ps1 -CoverageDirectory artifacts/coverage/Release
```

Repeat with `ReleaseLean` in both paths. See the
[complexity register](docs/complexity-exceptions.md) for review rules.

## Formatting and documentation

Run the formatting checks with the selected SDK and Node.js/npm.

```powershell
$env:TargetFramework = 'net10.0'
dotnet format Gravitas.slnx --severity error --verify-no-changes
Remove-Item Env:TargetFramework
npx --yes prettier@3.9.5 --check .
```

Omit `--verify-no-changes` to apply .NET formatting, or run Prettier with
`--write` and the paths you want to format. Select one framework while
formatting shared code. If the formatter cannot load project references, rebuild
before applying semantic fixes.

Update [guides](docs/site/guides) for public behavior and XML comments for
public types or members. Use relative Markdown links between guides. Build the
site against a Standard Release output.

```bash
dotnet build src/Gravitas/Gravitas.csproj -c Release -p:CopyLocalLockFileAssemblies=true
dotnet tool restore
dotnet tool run docfx docs/site/docfx.json --warningsAsErrors
```

Inspect changed pages in `docs/site/obj/_site`. See the
[Pages artifact instructions](docs/RELEASING.md#assemble-pages) for the full
check.

## Submit a focused pull request

Include the problem, the behavior change, and the checks you ran. Add regression
coverage for behavior changes and describe any API, package, or saved-data
impact. Exclude generated output. Follow the [contributor guide](AGENTS.md) and
[Code of Conduct](CODE_OF_CONDUCT.md).
