# Gravitas Benchmarks

Use the BenchmarkDotNet runner to measure Gravitas step, collision, query, and
allocation costs. The project also runs deterministic workload checks for
replay, support, and long-running scenes.

## Run a benchmark

Use the SDK selected by [global.json](../../global.json) and the .NET 10
runtime. From the repository root, build Release and list the available
selections.

```bash
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll list
```

Run an alias such as `collision-detection`. Arguments after the alias go to
BenchmarkDotNet.

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll collision-detection --filter "*Sphere*" --exporters json
```

Use [benchmark scenarios](SCENARIOS.md) to choose a workload, compare results,
or run against coordinated sibling sources. Report measured regressions in the
[benchmark backlog](../../docs/feature-work/benchmark-signal-hardening-backlog.md).

- [Sustained load and recovery](SCENARIOS.md#sustained-load-and-recovery)
- [Workload and Tuning guide](https://mrdav30.github.io/Gravitas/guides/WORKLOAD_TUNING.html)
- [API Reference](https://mrdav30.github.io/Gravitas/api/Gravitas.html)
