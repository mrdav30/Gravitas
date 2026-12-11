# Contributing to Gravitas

## Report an issue

Open a [GitHub issue](https://github.com/mrdav30/Gravitas/issues) with the
Gravitas version, package profile, runtime, expected result, and smallest
reproducer. For simulation bugs, include the starting state, ordered inputs, and
the first frame that diverges. Discuss substantial API or physics changes before
implementation. Report vulnerabilities through [SECURITY.md](SECURITY.md).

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

With the sibling checkouts beside Gravitas, run a serialized source build
from the repository root.

```bash
dotnet build Gravitas.slnx -c Debug -p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true -m:1 -p:BuildInParallel=false
```

Use the same configuration and source properties for a separate restore.
Keep other builds of those same sibling checkouts idle while this command
runs because they share project output directories.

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
