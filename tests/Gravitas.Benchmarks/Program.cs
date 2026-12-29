using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using BenchmarkDotNet.Configs;
using BenchmarkDotNet.ConsoleArguments;
using BenchmarkDotNet.ConsoleArguments.ListBenchmarks;
using BenchmarkDotNet.Jobs;
using BenchmarkDotNet.Loggers;
using BenchmarkDotNet.Reports;
using BenchmarkDotNet.Running;

namespace Gravitas.Benchmarks;

internal static class Program
{
    private static readonly BenchmarkCatalog _catalog = BenchmarkCatalog.Create(typeof(Program).Assembly);

    private static int Main(string[] args)
    {
        if (args.Length == 0)
        {
            return RunBenchmarks(BenchmarkSwitcher.FromAssembly(typeof(Program).Assembly), args);
        }

        string command = args[0];

        if (string.Equals(command, "verify-curved-workload", StringComparison.OrdinalIgnoreCase))
            return CurvedContactWorkload.Verify(args);

        if (string.Equals(command, "verify-quality-stacks", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
            return QualityStackWorkload.Verify();

        if (string.Equals(command, "verify-quality-stack-duration", StringComparison.OrdinalIgnoreCase)
            && (args.Length == 1 || args.Length == 2 && args[1] == "--strict"))
            return QualityStackWorkload.VerifyDuration(strict: args.Length == 2);

        if (string.Equals(command, "verify-quality-chains", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
            return ConstraintChainWorkload.Verify();

        if (string.Equals(command, "verify-quality-chain-duration", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
            return ConstraintChainWorkload.VerifyDuration();

        if (string.Equals(command, "verify-quality-ragdolls", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
            return ConstraintRagdollWorkload.Verify();

        if (string.Equals(command, "verify-quality-ragdoll-duration", StringComparison.OrdinalIgnoreCase)
            && (args.Length == 1 || args.Length == 2 && args[1] == "--strict"))
            return ConstraintRagdollWorkload.VerifyDuration(strict: args.Length == 2);

        if (string.Equals(command, "verify-quality-continuation", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
            return QualityContinuationWorkload.Verify();

        if (string.Equals(command, "verify-quality-mixed", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
            return MixedQualityWorkload.Verify();

        if (string.Equals(command, "verify-quality-work-energy", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
            return QualityWorkEnergyWorkload.Verify();

        bool supportProfile = args.Length == 1 || args.Length == 2 && args[1] == "2d";
        if (string.Equals(command, "verify-quality-stack-support", StringComparison.OrdinalIgnoreCase) && supportProfile)
            return QualityStackWorkload.VerifySupport(planar: args.Length == 2);

        if (string.Equals(command, "measure-quality-stack-support", StringComparison.OrdinalIgnoreCase) && supportProfile)
            return QualityStackWorkload.VerifySupport(measure: true, planar: args.Length == 2);

        if (string.Equals(command, "measure-quality-stack-density", StringComparison.OrdinalIgnoreCase)
            && (args.Length == 1 || args.Length == 2 && args[1] == "verify"))
            return QualityStackWorkload.RunDensity(verify: args.Length == 2);

        if (args.Length == 1 && string.Equals(command, "verify-formation-2d", StringComparison.OrdinalIgnoreCase))
            return FormationWorkload.Verify(spatial: false);

        if (args.Length == 1 && string.Equals(command, "verify-formation-3d", StringComparison.OrdinalIgnoreCase))
            return FormationWorkload.Verify(spatial: true);

        if (command is "scale-formation-2d" or "scale-formation-3d")
            return FormationScale.Verify(args, command == "scale-formation-3d");

        if (command == "unit-world-3d")
        {
            if (args.Length == 2 && args[1] is "distributed" or "distributed-soak")
                return Strategy3DWorkload.Verify(1024, cellSize: 1, soak: args[1] == "distributed-soak");
            if (args.Length == 2 && args[1] is "32" or "512" or "1024")
            {
                int count = int.Parse(args[1], CultureInfo.InvariantCulture);
                return FormationWorkload.Verify(true, new FormationScale(count, "shared", false, 1),
                    $"unit-world-3d-formation-{count}-v1");
            }
            Console.Error.WriteLine("Usage: unit-world-3d 32|512|1024|distributed|distributed-soak");
            return 1;
        }

        if (command == "sustain")
            return SustainedRun.Execute(args);

        if (command is "arena-3d" or "arena-2d")
            return ArenaWorkload.Verify(args, command == "arena-3d");

        if (command is "volley-2d" or "volley-3d")
            return VolleyWorkload.Verify(args, command == "volley-3d");

        if (command is "melee-2d" or "melee-3d")
            return MeleeWorkload.Verify(args, command == "melee-3d");

        bool spatialSoak = string.Equals(command, "soak-strategy-3d", StringComparison.OrdinalIgnoreCase);
        bool planarSoak = string.Equals(command, "soak-strategy-2d", StringComparison.OrdinalIgnoreCase);
        bool spatialStrategy = spatialSoak || string.Equals(command, "verify-strategy-3d", StringComparison.OrdinalIgnoreCase);
        if (spatialStrategy || planarSoak || string.Equals(command, "verify-strategy-2d", StringComparison.OrdinalIgnoreCase))
        {
            int actorCount = args.Length switch
            {
                1 => StrategyWorkload.ActorsPerRegion,
                2 when args[1] == "1024" => 1024,
                3 when spatialStrategy && args[1] == "1024" && args[2] is "4" or "8" or "16" => 1024,
                _ => 0
            };
            if (actorCount == 0)
            {
                Console.Error.WriteLine(spatialStrategy
                    ? $"Usage: {command} [1024 [4|8|16]]"
                    : $"Usage: {command} [1024]");
                return 1;
            }
            int cellSize = args.Length == 3 ? int.Parse(args[2], CultureInfo.InvariantCulture) : 8;
            return spatialStrategy ? Strategy3DWorkload.Verify(actorCount, cellSize, spatialSoak)
                : Strategy2DWorkload.Verify(actorCount, planarSoak);
        }

        if ((string.Equals(command, "list", StringComparison.OrdinalIgnoreCase) ||
             string.Equals(command, "ls", StringComparison.OrdinalIgnoreCase)) &&
            args.Length == 1)
        {
            _catalog.WriteAvailableSelections(Console.Out);
            return 0;
        }

        if (string.Equals(command, "help", StringComparison.OrdinalIgnoreCase) && args.Length == 1)
        {
            WriteUsage();
            return 0;
        }

        if (string.Equals(command, "all", StringComparison.OrdinalIgnoreCase))
        {
            if (args.Length > 1 && !args[1].StartsWith("-", StringComparison.Ordinal))
            {
                Console.Error.WriteLine("The 'all' selection cannot be combined with other benchmark aliases.");
                Console.Error.WriteLine();
                WriteUsage();
                return 1;
            }

            return RunBenchmarks(BenchmarkSwitcher.FromAssembly(typeof(Program).Assembly),
                EnsureAllBenchmarksSelected(args.Skip(1).ToArray()));
        }

        int aliasCount = 0;
        while (aliasCount < args.Length && !args[aliasCount].StartsWith("-", StringComparison.Ordinal))
            aliasCount++;

        if (aliasCount == 0)
        {
            return RunBenchmarks(BenchmarkSwitcher.FromAssembly(typeof(Program).Assembly), args);
        }

        Type[] selectedTypes = _catalog.Resolve(args.Take(aliasCount).ToArray(), out string unknownAlias);
        if (unknownAlias != null)
        {
            Console.Error.WriteLine($"Unknown benchmark selection '{unknownAlias}'.");
            Console.Error.WriteLine();
            WriteUsage();
            return 1;
        }

        return RunBenchmarks(BenchmarkSwitcher.FromTypes(selectedTypes),
            EnsureAllBenchmarksSelected(args.Skip(aliasCount).ToArray()));
    }

    private static int RunBenchmarks(BenchmarkSwitcher switcher, string[] args)
    {
        bool helpOrVersion = args.Length > 0 &&
            (string.Equals(args[0], "--help", StringComparison.OrdinalIgnoreCase) ||
             string.Equals(args[0], "--version", StringComparison.OrdinalIgnoreCase));

        // Empty summaries also represent parse failures. BDN's leading help/version
        // handler ignores later arguments, so validate those before allowing success.
        var (parsed, _, options) = ConfigParser.Parse(
            helpOrVersion ? args.Skip(1).ToArray() : args, ConsoleLogger.Default);
        if (!parsed)
            return 1;

        var build = Job.Default.WithCustomBuildConfiguration(
            typeof(Program).Assembly.GetCustomAttribute<AssemblyConfigurationAttribute>().Configuration);
#if USE_LOCAL_LSF_STACK
        // The generated executable otherwise adds unversioned transitive project
        // references, bypassing the explicit versions on our source-stack edges.
        build = build.WithMsBuildArguments("/p:UseLocalLsfStack=true",
            "/p:DisableTransitiveProjectReferences=true", "/p:BuildInParallel=false");
#endif
        // Keep explicit alternative toolchains; this project targets only .NET 10.
        if (!options.RunInProcess && !options.CoreRunPaths.Any() && string.IsNullOrEmpty(options.ClrVersion)
            && options.Runtimes.All(runtime => string.Equals(runtime, "net10.0", StringComparison.OrdinalIgnoreCase)))
            build = build.WithToolchain(new BenchmarkProjectToolchain(options.CliPath?.FullName, options.RestorePath?.FullName));
        // Mutate build settings only: a custom default job would override --job Dry.
        var config = DefaultConfig.Instance.AddJob(build.AsMutator());
        return GetExitCode(switcher.Run(args, config), helpOrVersion || options.PrintInformation ||
            options.ListBenchmarkCaseMode != ListBenchmarkCaseMode.Disabled);
    }

    private static int GetExitCode(IEnumerable<Summary> summaries, bool allowEmpty)
    {
        bool hasSummary = false;
        foreach (Summary summary in summaries)
        {
            hasSummary = true;
            // A successful early launch can leave results after a later child fails.
            // Inspect every execution, not only the aggregate result statistics.
            if (summary.HasCriticalValidationErrors || summary.Reports.Any(report =>
                    !report.Success || report.ExecuteResults.Any(execution =>
                        !execution.IsSuccess || execution.ExitCode != 0)))
                return 1;
        }

        return hasSummary || allowEmpty ? 0 : 1;
    }

    private static string[] EnsureAllBenchmarksSelected(string[] benchmarkArgs)
    {
        if (benchmarkArgs.Any(IsBenchmarkSelectionArgument))
            return benchmarkArgs;

        return new[] { "--filter", "*" }.Concat(benchmarkArgs).ToArray();
    }

    private static bool IsBenchmarkSelectionArgument(string argument)
    {
        return string.Equals(argument, "--filter", StringComparison.OrdinalIgnoreCase)
            || string.Equals(argument, "-f", StringComparison.OrdinalIgnoreCase)
            || string.Equals(argument, "--list", StringComparison.OrdinalIgnoreCase)
            || string.Equals(argument, "--help", StringComparison.OrdinalIgnoreCase)
            || string.Equals(argument, "--version", StringComparison.OrdinalIgnoreCase);
    }

    private static void WriteUsage()
    {
        Console.WriteLine("Usage:");
        Console.WriteLine("  dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll all --list flat");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-formation-2d");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-formation-3d");
        Console.WriteLine($"  {MeleeWorkload.Usage}");
        Console.WriteLine($"  {ArenaWorkload.Usage}");
        Console.WriteLine($"  {SustainedRun.Usage}");
        Console.WriteLine($"  {VolleyWorkload.Usage}");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll scale-formation-2d 256|512|1024|2048 shared|narrow|dense|split mass|cohorts 8");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll scale-formation-3d 256|512|1024|2048 shared|narrow|dense|split mass|cohorts 8|16");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-strategy-2d [1024]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-strategy-3d [1024 [4|8|16]]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll unit-world-3d 32|512|1024|distributed|distributed-soak");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll soak-strategy-2d [1024]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll soak-strategy-3d [1024 [4|8|16]]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-curved-workload [case]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-stacks");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-stack-duration [--strict]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-chains");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-chain-duration");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-ragdolls");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-ragdoll-duration [--strict]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-continuation");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-mixed");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-work-energy");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-stack-support [2d]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll measure-quality-stack-support [2d]");
        Console.WriteLine("  dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll measure-quality-stack-density [verify]");
        Console.WriteLine();
        Console.WriteLine("Leading arguments that do not start with '-' are treated as benchmark selections.");
        Console.WriteLine("Remaining arguments are forwarded to BenchmarkDotNet.");
        Console.WriteLine();
        _catalog.WriteAvailableSelections(Console.Out);
    }
}
