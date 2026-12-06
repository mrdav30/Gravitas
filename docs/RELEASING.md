# Releasing Gravitas

## Validate the candidate

1. Check the intended version with GitVersion and document API, dependency, and
   saved-data changes in [MIGRATION.md](MIGRATION.md). GitVersion owns the
   package version.
2. Verify upstream packages are available on NuGet. Update the runtime, test,
   and benchmark dependency references and the immutable sibling commits in
   [build-and-test](../.github/workflows/build-and-test.yml). Inspect resolved
   dependencies for both frameworks and profiles.
3. Run the build, tests, and
   [raw coverage gate](../CONTRIBUTING.md#coverage-gate) with
   `UseLocalLsfStack=false` in Standard and Lean. Run the same checks against
   the pinned sibling sources with `-p:UseLocalLsfStack=true` and
   `-p:DisableTransitiveProjectReferences=true`. Use `-m:1` for coordinated
   restore, build, and test. Also pass `-p:BuildInParallel=false` to the build
   so sibling references with explicit identities can share output safely.
4. Require all eight native Windows/Linux x64/ARM64 replay and coverage lanes.
   The [capture procedure](../AGENTS.md#replay-conformance-captures) documents
   the local comparator command and provenance requirements.
5. Open both `.nupkg` files. Check their install commands, icon, license,
   dependency groups, and DLL/XML pairs under `lib/netstandard2.1` and
   `lib/net10.0`. Standard exposes some generated MemoryPack methods as public
   on .NET Standard and implements the interfaces explicitly on .NET 10. Verify
   the corresponding symbol packages. For downstream DLL-bundling adapters,
   rebuild and exercise each shipped profile against a complete matching
   dependency set. Exercise representative old saves and replays when
   persistence or physics behavior changes.

## Assemble Pages

Capture the live guide routes and anchors, API reference, and coverage entry
points before a site move. DocFX publishes `guides/` and `api/` from
`docs/site`. ReportGenerator publishes coverage under `coverage/`. Compare the
assembled output with the capture. Class and member routes may change with a
documented API break. Generated coverage source anchors follow the current
source and report-generator version.

Start with a fresh Standard package-mode build and raw coverage results. Use
Python 3 and ReportGenerator from your PATH. Use fresh output directories,
including `docs/site/obj/api` and `docs/site/obj/_site`. Stale metadata can keep
removed members in the site.

```powershell
./.assets/scripts/assert-full-coverage.ps1 -CoverageDirectory artifacts/coverage/Release
dotnet build src/Gravitas/Gravitas.csproj -c Release -p:UseLocalLsfStack=false -p:CopyLocalLockFileAssemblies=true
dotnet tool restore
dotnet tool run docfx docs/site/docfx.json --warningsAsErrors
reportgenerator "-reports:artifacts/coverage/Release/**/coverage.cobertura.xml" "-targetdir:artifacts/coverage-report" "-reporttypes:Html;MarkdownSummaryGithub;Badges;JsonSummary" "-filefilters:-**/MemoryPack.Generator/**;-**/*.g.cs;-**/obj/**"
New-Item -ItemType Directory -Force artifacts/pages/coverage | Out-Null
Copy-Item docs/site/obj/_site/* artifacts/pages -Recurse
Copy-Item artifacts/coverage-report/* artifacts/pages/coverage -Recurse
python .assets/scripts/check-pages.py artifacts/pages docs/site/guides
```

The [Pages workflow](../.github/workflows/coverage.yml) runs the raw coverage
gate before creating the report, builds DocFX with warnings as errors, and
uploads the validated combined site after a successful main-branch build.

## Package and publish

- Use [set-version-and-build.ps1](../.assets/scripts/set-version-and-build.ps1)
  with GitVersion.Tool installed to build the Standard and Lean framework ZIPs
  in `artifacts/releases`.
- Promote the validated candidate to `main`. After Pages deploys, confirm the
  public guide, API, and coverage links.
- The repository owner publishes the GitHub release for the approved
  `vMAJOR.MINOR.PATCH` tag.
  [Publish NuGet Packages](../.github/workflows/publish-nuget.yml) checks the
  tag against GitVersion, builds and tests both profiles, and publishes the
  verified NuGet package set through trusted publishing.
- Check both published package IDs, versions, READMEs, and dependency groups.
