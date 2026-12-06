# Gravitas

Gravitas gives .NET games and simulations deterministic fixed-point physics for
lockstep play. Run 2D, 3D, or mixed 2D/3D worlds with collision detection,
spatial queries, and replay hashes.

## Install

Choose one profile across your LSF dependencies. Both target `netstandard2.1`
and `net10.0`.

| Profile  | .NET CLI                           | Serialization                       |
| -------- | ---------------------------------- | ----------------------------------- |
| Standard | `dotnet add package Gravitas`      | JSON and MemoryPack                 |
| Lean     | `dotnet add package Gravitas.Lean` | JSON without the MemoryPack runtime |

## Learn more

- [Getting Started](https://mrdav30.github.io/Gravitas/guides/GETTING_STARTED.html)
- [Guides](https://mrdav30.github.io/Gravitas/#guides)
- [API Reference](https://mrdav30.github.io/Gravitas/api/Gravitas.html)
- [Migration Guide](https://github.com/mrdav30/Gravitas/blob/main/docs/MIGRATION.md)
