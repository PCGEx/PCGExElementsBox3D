<!-- minified-branch-notice -->
> [!IMPORTANT]
> **This is a minified branch, generated from [`5.9`](https://github.com/PCGEx/PCGExElementsBox3D/tree/5.9) at [`e6f439c`](https://github.com/PCGEx/PCGExElementsBox3D/commit/e6f439cc880d91c75ba9581ca324c7349898ac98).** Same code, with each module compiled as one file, which cuts build time and the size of the compiled plugin.
>
> Do not commit here: every generation overwrites this branch. Read, patch and open pull requests against `5.9`. Details: [Minified Source](https://pcgex.gitbook.io/pcgex/getting-started/installation/minified-source).

![UE 5.8](https://img.shields.io/badge/UE-5.8-darkgreen)
<p align="center">
  <img width="320" alt="Logo_Centered" src="https://raw.githubusercontent.com/PCGEx/PCGExElementsBox3D/refs/heads/main/Resources/Box3d_Logo.png" />
</p>
<h1 align="center">PCGEx + Box3D</h1>

<p align="center">
  <strong>Rigid body simulation inside PCG graphs, powered by <a href="https://github.com/erincatto/box3d">Box3D</a></strong><br>
  Drop, pile up, hang and break things while the graph generates. Beta / experimental.
</p>

<p align="center">
  <a href="https://pcgex.gitbook.io/pcgex">Documentation</a> •
  <a href="https://discord.gg/mde2vC5gbE">Discord</a>
</p>

## Built on Box3D

**All the physics in this plugin is [Box3D](https://github.com/erincatto/box3d), by [Erin Catto](https://github.com/erincatto).**
Every contact, stack and joint is solved by it, and this plugin would not exist without it. What PCGEx adds is the bridge between Box3D and PCG: points, meshes and clusters in, settled points out.

Box3D is open source, under the MIT license. An unmodified copy ships with the plugin, so there is nothing else to install: see [Source/ThirdParty/Box3D](Source/ThirdParty/Box3D) for its version and license. If you like what this plugin does, go give [Box3D](https://github.com/erincatto/box3d) a star.

### Why not Chaos?

Chaos simulates your game world as you play. This plugin needs the opposite: a private world that is created inside a node, runs to the end at once, and disappears, with no actors or components involved. Box3D is a small standalone library designed to be used that way : any PCG point can have any simulation shape or data set-up in the PCG graph, with any simulation setting driven by attributes.

## What it does

- **Settle points.** Scatter them in the air and get believable piles, with real mesh collision, simplified primitives, dynamic meshes...
- **Simulate clusters.** Edges become ropes, rods, springs or ball joints, for cables, nets, chains and bridges. Pin some points, let the others hang, and let edges break under load.
- **Collide with your level.** Landscapes, meshes, actors, dynamic meshes, or plain points.
- **Same input, same result.** Simulations are deterministic, no matter how many threads they run on.
- **Nothing left to simulate at runtime.** It all happens while the graph executes, and what comes out is regular PCG data.
- **Know what happened.** Write what settled, how far it moved, what it touched, how hard it hit, and more, to use in the rest of the graph.


## Requirements

- **Unreal Engine 5.8**.
- **[PCGExtendedToolkit](https://github.com/Nebukam/PCGExtendedToolkit)**.

## AI disclaimer

This plugin was developed with the assistance of [Claude Code](https://claude.com/claude-code). That doesn't mean it's slop, just that it took me a fraction of the time of writing everything by hand .o/
