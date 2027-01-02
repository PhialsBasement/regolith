# Regolith

True-scale planets for Godot 4.7, as a C++ GDExtension. Every body is a
cube-sphere displaced by its real elevation data, flown from orbit down to
the ground in one take, under a physically based atmosphere and the real
night sky, with orbital mechanics between the planets.

![Standing on Phobos: Mars turns from day to a crescent](docs/media/phobos.gif)

| ![Orbit to ground](docs/media/descent.gif) | ![Sunset on Solarium](docs/media/solarium_sunset.gif) |
|---|---|
| 400 km orbit to 3 m over Mars, one take | Sunset on Solarium, its clouds lit from below |

| ![](docs/media/mars_limb.jpg) | ![](docs/media/solarium_storm.jpg) | ![](docs/media/mars_high.jpg) |
|---|---|---|
| 400 km orbit | A storm on Solarium | 40 km up, through the dust |
| ![](docs/media/valles_marineris.jpg) | ![](docs/media/mars_from_phobos.jpg) | ![](docs/media/mercury_orbit.jpg) |
| Valles Marineris | Mars from Phobos | Mercury from 300 km |

Everything above is rendered in engine: the included example's Mars
(MOLA/HRSC), Mercury (MESSENGER) and Phobos at their real positions,
and Solarium, a generated wet world from the game mors (eroded
synthesis, the "Wet" weather, rain and clouds).

**Built on Regolith: [MORS](https://store.steampowered.com/app/4950970/MORS/),
a game set on true-scale Mars. If you like what you see, wishlist it on
Steam.**

## Orbital mechanics

`RegolithSystem` flies vessels the way KSP does, at true scale: gravity
from every body and the Sun, patched conics between spheres of influence,
vessels on rails when far away or under time warp (`set_warp`, up to
10,000,000x), and an impact (`vessel_impact`) when a coasting vessel meets
the ground. Plan transfers with `get_body_state_at` (where a body will be)
and fly them with thrust on any `RigidBody3D` carrying a `RegolithVessel`.
A vessel put on rails while at rest against the ground (under 2 m/s) is
landed, pinned to its body, when it is near the terrain or rests on a body
Regolith does not fly (a building, a deck) or on a landed vessel; otherwise
it coasts on its orbit. A `RigidBody3D` reports what it rests on only with
`max_contacts_reported` above 0.

Near a body the render frame turns with it, so its ground stands still;
above `rotating_altitude` (in orbit) it does not, and the ground moves
through it. In a double-precision build nothing is ever moved to switch
frames: changing focus, crossing `rotating_altitude` or entering another
sphere of influence keeps every position (`frame_shifted` still fires,
with an identity transform). A single-precision build re-centres the
frame on its focus instead (`floating_origin`). While the ground moves
through the frame, Regolith keeps its own terrain and landed vessels on
it; put the roots of your own body-fixed nodes (a base, a grid of
structures) in the group `regolith_fixed`, with the meta `regolith_body`
naming their body (without it, the dominant body when the root joins).
Roots on another body than the dominant one move through the frame
always and are kept on their spot every tick. Roots on the dominant
body stand still while the frame turns with it; while it does not, those
within `fixed_range` (2.5 km by default) of the camera or of any vessel
under physics are kept on their spot every tick, the rest put back once
when they come near or the frame turns with the body again
(`get_stats()["fixed_carried"]` counts the roots moved each tick).

## The engine

Regolith is made for Godot 4.7.2 with a few renderer patches and
double precision. `engine/build_godot.sh` (or `build_godot.ps1` on
Windows) builds that Godot, editor and export templates. On a stock
Godot it still runs, slowly, and warns you. See `engine/README.md`.
One patch keeps billboards (`Label3D`, `Sprite3D`) precise far from
the render origin, where a stock double build moves them by tens of km.

### Very large worlds

A double-precision build keeps positions exact 10^11 m from the render
origin, but not everything in Godot does:

- **Physics.** Jolt's broad phase stores bounds in floats, so far
  from the origin every query tests every body nearby. A ray near a
  planet 3.6 x 10^11 m out cost about 0.34 ms with Jolt and 0.003 ms with
  GodotPhysics3D, which is double throughout in a double build. Use
  GodotPhysics3D for space-scale worlds.
- **Particles.** With `skip_vertex_transform`, a double build applies
  a particle's own transform twice (`scene_forward_clustered.glsl`).
  Leave it off in particle shaders.

## Bodies from DEMs

`tools/make_body.py` turns any global elevation raster GDAL can read
(GeoTIFF, PDS IMG, JPEG 2000 and more) into a body:

```
pip install rasterio numpy
tools/make_body.py Vesta_Dawn_HAMO_DTM_DLR_Global_48ppd.tif --name vesta --out data/packs
```

It takes the radius from the DEM's coordinate system, tells heights
from radii, handles projected or geographic grids and 0..360 or
-180..180 longitudes, warps in chunks (rasters bigger than memory
are fine), and bakes `NAME_height.rgp` down to the level the data
supports. Point a `RegolithBody`'s `pack_path` at it.

Underneath is `regolith_bake dem`, which reads a plain global float32
grid and also takes a datum raster (an areoid or selenoid) for
bodies whose heights are over one. `tools/verify_pack.py dem`
checks a baked pack against its grid independently.

A body generated on the cube grid rather than sampled from a raster
bakes with `regolith_bake cube --name NAME --faces DIR --m M
--datum-radius R --out DIR`: six `face_<0..5>.f32` files of (M+1)^2
heights, every coarser level made from them.

## Ground below the data

A pack holds a body's relief down to its own spacing; a
`RegolithBody`'s `synthesis` adds the ground below it, as tiles
stream in:

- `Mars`: mors's terrain passes, carried to the finest level: detail
  and dunes, roughness, small craters, ripples and hummocks, thermal
  weathering (`docs/synth.md`);
- `Phobos`: no added ground, only its dark regolith colouring;
- `Eroded`: for a body whose pack holds only its large-scale
  relief. An erosion filter (after Rune Skovbo Johansen's Advanced
  Terrain Erosion Filter) cuts gullies, one octave per level, carried
  from each tile to its children; ridged hill country from 2 km to
  128 m rises where the ground is rugged or the pack is steep; uneven
  ground and wind dunes come down to about a metre. Its tiles agree
  bit for bit within and across faces.

The synthesised ground is the same on every machine: its maths (sin,
cos, exp and friends) come from fixed polynomials, never the C
library. Set `collision_level` to the
level drawn near the player (15 for `Eroded`) so walkers stand on the
finest hills, not inside them.

## Sky and atmosphere

`RegolithAtmosphere` draws the sky, the haze and the light as one
physically based model (Hillaire 2020): no sky shader, no painted
colours. Set `air` to a preset (`Mars`, `Earth`, `None` for an
airless body) or to `Custom` and give the air's gas (Rayleigh),
aerosol (Mie) and ozone coefficients per km. From those it
renders, as a compositor pass costing about 0.25 ms:

- the sky from anywhere: the ground, the stratosphere, orbit;
- aerial perspective on all geometry (Godot's fog is switched off);
- the sun's colour and strength through the air, and the ambient
  light from the sky and sunlit ground, set on the scene each frame;
- the night sky: the 9,096 stars of the Yale Bright Star Catalogue
  at their true positions, brightness and colour, and NASA's
  Milky Way, on a dark-adapting eye (`night_vision` caps it).

The sky draws nothing you could fly to: planets and moons are
`RegolithBody` nodes. Mars's dust follows `dust_tau`, which
`RegolithWeather` sets; `dust_scale` (1 by default) is the share
of it the air renders, for a game that wants a clearer or hazier
look than the optical depth its weather reports.

Each body with air gets its own `RegolithAtmosphere`. They all join
the `regolith_atmospheres` group. While the system's dominant body
has one, that one draws the sky and sets the sun and the others step
aside; with none, every atmosphere draws as before.

Data: Yale Bright Star Catalogue, 5th ed. (Hoffleit and Warren,
1991). Milky Way: NASA/Goddard Space Flight Center Scientific
Visualization Studio, Deep Star Maps 2020. `tools/make_sky_data.gd`
rebuilds `regolith_stars.res` and `regolith_milkyway.res` from them.

`RegolithAtmosphere.get_ground_light(sun_cosine)` gives the sky and
sun light on level ground for a sun at that height, from the air's
own tables: how bright a game's shadows will be under a given air.

`RegolithSystem.get_sun_visibility(position)` says how much of the
sun's disc clears the terrain at a point, 0 to 1, from the same
horizon maps the terrain's shadows are drawn from: a point is dark
exactly where its ground is drawn in shadow. Near the camera it sees
every ridge; elsewhere the always-loaded coarse levels see the large
relief (about 13 km apart on Mars). Eclipses are `get_sun_visible`.

## Weather and clouds

`RegolithWeather` runs a closed-form climate for its body: dust and
regional storms, winds, ground and air temperatures, seasonal caps
and frost, water vapour and cloud. Its seasons and hours come from
the body's own orbit and spin. Everything else is its `config`
dictionary, and every key left out is Mars's:

- the body and its air: `radius`, `gravity`, `sol_s`,
  `obliquity_deg`, `eccentricity`, `perihelion_ls`, `solar_flux`,
  `scale_height`, `datum_pressure`, `r_gas`, `gamma`, and how the
  air cools with height (`lapse_low`, `lapse_high`, `lapse_turn_m`,
  `air_floor_k`);
- the climate model: storm sites and seasons, the winds, the
  temperatures, the cap tables (`cap_north`, `cap_south`) and the
  frost point, the vapour columns, the cloud levels and each cloud
  kind. Every key is a field of `ClimateModel` in
  `core/include/regolith/climate_model.hpp`, with its unit and its
  Mars value.

A key of the wrong shape or out of range is reported and keeps
Mars's value.

The weather's `preset` picks the climate the config starts from:
`Mars`, or `Wet`, a world with storms, afternoon towers over warm
ground and low cloud decks. Either is fitted to its body: its day,
seasons, size and gravity come from the `RegolithBody` it runs on.
At any point the weather reports rain or snow
(`get_precipitation`, mm/h and the share falling as snow), lightning
(`get_lightning`, flashes per km^2 per hour), cloud
(`get_cloud_cover`, `get_cloud_extinction`) and how wet the ground is
(`get_ground_wetness`), and the terrain darkens where it is wet.

`RegolithPrecipitation` draws the rain and snow round the camera:
drops held still in the world as the camera moves, slanted by the
wind, stopped by every collider and by the ground itself, dug ground
included, and shortening into whatever they land on. It throws
lightning at the weather's rate: a bolt, a flash of light, and the
`lightning_flash(position, distance_m)` signal for thunder
(`strike_at`, `strike_at_point` for a game's own strikes).

`RegolithClouds` draws the weather's clouds as sheets:
`sheet_gap`, `sheet_thickness` and `streak` (3 km, 600 m and 6 for
Mars's ice clouds) shape them, and `coverage_gain` turns the
weather's cloud into drawn cover. The clouds are lit by the sun
above them while the ground under overcast is dimmed, and the air's
haze falls on them only toward the horizon, so a storm overhead
stands clear. `get_cover(position)` is the cover drawn over a point,
for a game that names the sky; cloud nodes join the
`regolith_clouds` group.

## Digging and building ground

`RegolithBody.add_volume_edit(kind, position, radius, normal,
strength)` digs (kind 0), fills (1) or levels to a plane (2). The
ground round an edit becomes a volume: 16 m chunks meshed at 1 m from
the terrain and every edit, with the terrain masked away underneath,
and collision where colliders are. `volume_change` says how many m^3
an edit would move first (negative when it digs);
`get_volume_edits` / `set_volume_edits` save and restore them.
Dug ground shades the sun underground and stops the rain, and
`RegolithSystem.get_ground_hit(from, to)` marches a segment through
the terrain and the edits to where it first meets rock.

Below a body's surface `RegolithSystem.get_gravity(position)` falls
off toward its centre, as it does inside a real body.

`RegolithBody.get_ground_radii(latlon_deg)` gives the final ground at
any lat/lon pairs, streamed in or not: where to stand a tree or a base
nobody has walked to yet. New ground is made on the calling thread, so
ask from a worker.

## Forests: Talus

`RegolithTalus` is Nanite-style level of detail for Godot, made for
forests: after the idea behind Unreal's Nanite, it draws one very
detailed mesh at up to 123,361 places with no LOD models. The mesh is stored as a hierarchy of small triangle
clusters (`.rgt`), and each frame the GPU picks the coarsest ones whose
error stays under a pixel (`error_pixels`), so a tree keeps its leaves
up close and costs little far away. Foliage can turn to voxels at a
distance. Talus casts its own sun shadows and counts in SDFGI.

Bake once, from the game's own `MeshInstance3D`s:

```gdscript
# the meshes, the node they are placed relative to, the file, and the
# materials that may turn to voxels far away (foliage); "" on success
var error := RegolithTalus.bake([trunk, leaves], tree, "res://oak.rgt", [leaf_material])
```

then draw it, running game only (the editor shows nothing):

```gdscript
var talus := RegolithTalus.new()
add_child(talus)
talus.mesh_path = "res://oak.rgt"
talus.sun_path = talus.get_path_to($Sun)     # the DirectionalLight3D it is shadowed from
talus.set_instances(transforms)              # Transform3Ds relative to the node
```

It is shaded by your materials: saved `ShaderMaterial`s, whose
`vertex()` may move it (wind). Set `cull_margin` to how far that moves
a vertex, and `wind_distance` to stop it running far away. A
`StandardMaterial3D` can't be read and draws in a plain colour; convert
it to a `ShaderMaterial` first. `talus_bake IN.glb OUT.rgt` bakes from
glTF outside Godot.

One node can draw many meshes, and should: they share its lists and its
shadow map, so another kind of rock costs little more than its own mesh.

```gdscript
talus.mesh_paths = ["res://rock_a.rgt", "res://rock_b.rgt", "res://oak.rgt"]
talus.set_instances(transforms, kinds)       # kinds[i]: which of mesh_paths transforms[i] is
```

Several `RegolithTalus` nodes on one camera shadow each other and the
rest of the scene; give them all the same `sun_path`. Each takes about
a gigabyte of video memory, so keep them few.

Talus needs Godot with Regolith's patches (0005 to 0007) and a GPU with
64-bit image atomics; without them it says so once and draws nothing.

## Example

Open `addons/regolith/example/regolith_example.tscn` and run it:
two planets, Mars (with its air) and Mercury (airless), at their
real positions for today's date, and Phobos as a bonus moon. Fly
with the mouse and WASD (speed follows the height, up to an AU
in seconds between the planets), or jump with 1 to 5. Its packs
are small: the global DEMs to cube level 3, the finer detail
synthesised. Mercury: MESSENGER Global DEM 665 m v2 (USGS
Astrogeology). Mars: MOLA/HRSC blended DEM. Phobos: Gaskell's
shape model. Cut a big pack down the same way with
`regolith_bake slice --in A.rgp --out B.rgp --max-level 3`.

Any number of planets can share one `RegolithSystem`: the body
without an orbit table named by `body` is the centre, and every
other such body sits at its own orbit round the sun (its
`preset`). The sun's direction and brightness follow the camera.
A body with an orbit table (`orbit_path`) is a moon of the planet
its `orbit_parent` names, or of the centre when that is empty.

## Terrain surfaces

What the ground looks like is a *surface*: one `.gdshaderinc` set
on a `RegolithBody`'s `surface_path`. Regolith inlines it into its
terrain core (geometry, heights, terrain shadows, the sun and sky
per point), so a surface only decides the material. Leave
`surface_path` empty for `regolith_surface_default.gdshaderinc`:
procedural, no textures, ground coloured by height with rock on
slopes, all of it tunable from its uniforms.

A surface declares any uniforms it wants and one function:

```glsl
uniform vec3 sand : source_color = vec3(0.6, 0.4, 0.3);

void surface(TerrainPoint p, inout TerrainSurface s) {
	s.albedo = mix(sand, vec3(0.3), smoothstep(0.1, 0.3, p.slope));
	s.roughness = 0.9;
}
```

`TerrainPoint p` gives, per pixel: `normal`, `up` (model space),
`slope` (1 - cos, 0 level), `height` (m over the reference radius),
`body_dir` (body-fixed unit vector: latitude `asin(z)`, longitude
`atan(y, x)`), `local` (face metres, precise near the camera),
`noise_m` (metres wrapping every 20 km, for tiling noise), `dd`
(screen gradients of `local`, for `textureGrad`), `geology`,
`axis_x` / `axis_y` (tangents), `eye_height` and `ring`.

`TerrainSurface s` starts at sensible defaults; set any of
`albedo`, `roughness`, `specular`, `normal` (model space),
`normal_map` with `normal_map_depth` (tangent space along
`axis_x` / `axis_y`), `ao`, `ao_light_affect` and `emission`.

**Legacy path:** `clip_quads = 0` selects the old per-tile CDLOD
terrain (`regolith_terrain.gdshader`). It carries MORS's fixed Mars
ground material, ignores `surface_path` and the per-point air light,
and is kept for reference only, unmaintained; Regolith warns when a
body uses it. Leave `clip_quads` at its default (256).

For textures that tile exactly at planet scale, the core offers
precise per-ring domains: `domain(id)` and `domain_scale(id)`.
Set a surface's uniforms from code with
`RegolithBody.set_material_param(name, value)`. The surface works
on stock Godot too: Regolith fits the combined shader to the engine.

## Bodies

Each `RegolithBody` takes a `preset` (Mercury to Neptune, the Moon,
Phobos, Deimos, Vesta, Ceres) filling its rotation, orbit and
gravity, all of which can then be set by hand.

## Layout

- `core/`: maths, projection, tile keys, frames. No Godot dependency;
  shared by the extension and the baker.
- `gdext/`: the Godot extension.
- `tests/`: core unit tests.
- `addon/`: the `.gdextension` file, copied next to the built library.
- `thirdparty/godot-cpp/`: submodule, pinned to `10.0.0-stable` (Godot
  4.7 API).

## Build (Linux)

Needs git, CMake 3.20+, Ninja, GCC or Clang with C++20, and Python 3
(godot-cpp generates its bindings with it). zstd and godot-cpp are
submodules and compiled in; nothing else is needed.

```
# Ubuntu / Debian
sudo apt install git cmake ninja-build g++ python3
# Arch
sudo pacman -S git cmake ninja gcc python
```

The Windows libraries cross-compile with MinGW-w64
(`x86_64-w64-mingw32-gcc`): `mingw-w64` on Ubuntu, `mingw-w64-gcc`
on Arch. `tools/package_release.sh` also needs `strip` (binutils).

Clone with `--recursive`, or fetch the submodules afterwards:

```
git submodule update --init
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 16
./build/regolith_core_tests
```

The built addon lands in `dist/addons/regolith/`, or in
`../addons/regolith/` when Regolith sits in a game as a submodule
(override with `-DREGOLITH_ADDON_DIR=...`). `tools/build_all.sh`
builds all eight libraries; `tools/package_release.sh VERSION`
then makes the release downloads in `release/`.

## Installing a release

No compiling needed. From a release, take:

- `regolith-VERSION-addon.zip`: unzip into your project, giving
  `addons/regolith/` (all eight libraries, the example included).
- `godot-4.7.2.stable.double-regolith-linux-editor.zip` or
  `...-windows-editor.zip`: the patched double-precision Godot
  editor. Open your project with it.
- `godot-4.7.2.stable.double-regolith-export-templates.tpz`: in
  that editor, Editor > Manage Export Templates > Install from File.

Godot's own licence (MIT) is in the editor downloads.

## Exporting

Build every library first: `tools/build_all.sh` makes Linux and
Windows, debug (editor) and release (exports), double and single
(Windows cross-compiles with MinGW-w64, see Build). Export with the
double-precision templates `engine/build_godot` builds.

Regolith reads its packs (`.rgp`, `.rge`) and maps with plain file
calls. Add them to the export (`include_filter`, e.g.
`addons/regolith/example/data/*`): at first launch Regolith copies
each one out of the `.pck` into `user://regolith_data/`, once. For
multi-gigabyte packs, ship them as loose files beside the
executable, at the same relative path (`res://data/x.rgp` as
`data/x.rgp`): Regolith uses those directly, with no copy.

Talus meshes (`.rgt`) always ship as loose files, the same way.
Talus's shader sources go into the export by themselves.

## License

Copyright (c) 2026 PhialsBasement. Regolith is licensed under the
[Mozilla Public License 2.0](LICENSE).

In short: use it in any project, free or commercial, open or closed,
at no cost. Your own code, scenes and assets stay yours, under any
licence you choose. If you ship changes to Regolith's own files,
those changed files stay under the MPL and their source must be
available, with the licence and copyright notices kept. The
`LICENSE` file is the binding text; this summary is not.

Third-party parts keep their own licences: godot-cpp (MIT),
FastNoiseLite (MIT), meshoptimizer (MIT), cgltf (MIT), zstd (BSD),
and the data credited above (NASA, USGS and
ESA planetary data, the Yale Bright Star Catalogue).
