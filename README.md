# Gravitas

![Gravitas icon](https://raw.githubusercontent.com/mrdav30/Gravitas/main/icon.png)

**Deterministic fixed-point physics for lockstep games and simulations.**

[![Build](https://github.com/mrdav30/Gravitas/actions/workflows/build-and-test.yml/badge.svg?branch=main)](https://github.com/mrdav30/Gravitas/actions/workflows/build-and-test.yml)
[![Coverage](https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fmrdav30.github.io%2FGravitas%2Fcoverage%2FSummary.json&query=%24.summary.branchcoverage&suffix=%25&label=coverage&color=brightgreen)](https://mrdav30.github.io/Gravitas/coverage/)
[![NuGet](https://img.shields.io/nuget/v/Gravitas.svg)](https://www.nuget.org/packages/Gravitas)
[![API](https://img.shields.io/badge/docs-API-f4511e)](https://mrdav30.github.io/Gravitas/)
[![License](https://img.shields.io/github/license/mrdav30/Gravitas.svg)](LICENSE)
[![Discord](https://img.shields.io/badge/discord-join%20community-5865F2?logo=discord&logoColor=white)](https://discord.gg/mhwK2QFNBA)

Gravitas is a physics library for .NET games, replays, and simulations that
advance from the same inputs on multiple machines. Hosts own the fixed timestep
and supply transforms. Each world owns its bodies, colliders, queries, and
diagnostics.

- **Choose your dimensions.** Run pure 2D, pure 3D, independent worlds, or
  explicit mixed 2D/3D contacts.
- **Build your scene.** Use primitive, mesh, and compound colliders, along with
  joints, rigid bodies, and continuous collision detection for fast movers.
  Spatial bodies can opt into
  [mass-dependent quadratic drag](docs/site/guides/RUNTIME_ARCHITECTURE.md#opt-in-quadratic-linear-drag).
- **Inspect and replay it.** Use ordered spatial queries, replay hashes, and
  diagnostics that your host can render or log.

## Install

Choose one profile across your LSF dependencies. Both target `netstandard2.1`
and `net10.0`.

| Profile  | Install command                    | Serialization                       |
| -------- | ---------------------------------- | ----------------------------------- |
| Standard | `dotnet add package Gravitas`      | JSON and MemoryPack                 |
| Lean     | `dotnet add package Gravitas.Lean` | JSON without the MemoryPack runtime |

## Get started

Configure GridForge coverage and bind your host objects to a
`GravitasWorldContext`. After applying each frame's inputs, advance physics and
read the replay hash.

```csharp
context.Simulate();
context.LateSimulate();
var replayHash = context.ComputeReplayHash();
```

- [Getting Started](https://mrdav30.github.io/Gravitas/guides/GETTING_STARTED.html)
  walks through creating and stepping your first world.
- [Guides](https://mrdav30.github.io/Gravitas/#guides) cover host integration,
  geometry limits, collisions, queries, and replay.
- [API Reference](https://mrdav30.github.io/Gravitas/api/Gravitas.html) covers
  types and members.
- [Migration Guide](docs/MIGRATION.md) explains changes between releases.

See [Contributing](CONTRIBUTING.md) to build, test, or submit a change. Gravitas
is available under the [MIT License](LICENSE).
