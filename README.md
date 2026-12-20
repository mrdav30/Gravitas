# Gravitas

![Gravitas icon](https://raw.githubusercontent.com/mrdav30/Gravitas/main/icon.png)

**Deterministic physics**

[![Build](https://github.com/mrdav30/Gravitas/actions/workflows/build-and-test.yml/badge.svg?branch=main)](https://github.com/mrdav30/Gravitas/actions/workflows/build-and-test.yml)
[![Coverage](https://mrdav30.github.io/Gravitas/coverage/badge_branchcoverage.svg)](https://mrdav30.github.io/Gravitas/coverage/)
[![API](https://img.shields.io/badge/docs-guides%20%26%20API-f4511e)](https://mrdav30.github.io/Gravitas/)
[![License](https://img.shields.io/github/license/mrdav30/Gravitas.svg)](LICENSE)
[![Discord](https://img.shields.io/badge/discord-join%20community-5865F2?logo=discord&logoColor=white)](https://discord.gg/mhwK2QFNBA)

Gravitas is a physics library for .NET games, replays, and simulations that
advance from the same inputs on multiple machines. Hosts own the fixed timestep
and supply transforms. Each world owns its bodies, colliders, queries, and
diagnostics.

- **Choose your dimensions.** Run pure 2D, pure 3D, independent worlds, or
  explicit mixed 2D/3D contacts. [Mixed friction](docs/site/guides/COLLISION_RESPONSE.md#mixed-response)
  lets riders move and turn a dynamic slab while its height stays fixed.
- **Build your scene.** Use primitive, mesh, and compound colliders, along with
  body-relative overlap attachments, joints, rigid bodies, and continuous
  collision detection for fast movers. Add or remove solid compound parts
  between steps while keeping the same body and collider registration.
- **Find walkable ground.** Use [physical support queries](docs/site/guides/QUERY_SERVICES.md#physical-3d-support)
  in 2D or 3D to select a floor even when a steeper part of the same compound
  is closer. Hosts can cap work and reuse scratch storage.
- **Inspect and replay it.** Use ordered spatial queries, replay hashes, and
  diagnostics that your host can render or log.

## Install

```bash
dotnet add package Gravitas
```

Gravitas targets .NET Standard 2.1 and .NET 10. Compare the Standard and Lean
profiles in the
[package table](https://mrdav30.github.io/Gravitas/#package-family).

## Get started

Configure GridForge coverage and bind your host objects to a
`GravitasWorldContext`. After applying each frame's inputs, advance physics and
read the replay hash.

```csharp
context.Simulate();
context.LateSimulate();
var replayHash = context.ComputeReplayHash();
```

## Learn more

- [Getting Started](https://mrdav30.github.io/Gravitas/guides/GETTING_STARTED.html)
- [Guides](https://mrdav30.github.io/Gravitas/#guides)
- [API Reference](https://mrdav30.github.io/Gravitas/api/Gravitas.html)
- [Migration Guide](docs/MIGRATION.md)
- [Contributing](CONTRIBUTING.md)
