# JiggleTissue (Unity, Built-in Render Pipeline)

This package ports the soft-tissue simulation of `index.html` to Unity 2022.3.

- **Physics**: a one-to-one C# port. Each side has three masses, integrated explicitly at 2000 Hz, with viscoelastic springs and J-curve ligaments.
- **Rendering**: a vertex shader reproduces the displacement field of `index.html`. A compute shader computes the volume correction.
- **Shape**: the rest shape of the breasts (centroid, extents, chest wall, volume and volume quadrature) comes from the body model. The demo uses the two models of `index.html`, CK_Torso_Clothed and CK_Torso_Fold_Inner_Rounded.

| File | Contents |
|---|---|
| `Runtime/TissueSim.cs` | The physics (double precision, no UnityEngine dependency), `TissueShape` (the rest shape), and `FrameStepper`, which runs the substeps from per-frame poses |
| `Runtime/TissueWarp.cs` | The displacement field in C#: the forward map (Newton's method), the masks and the volume correction. It serves as the reference for the shaders and as the CPU fallback |
| `Runtime/TissueShapeAsset.cs` | A ScriptableObject that holds a model's rest shape (`Create > JiggleTissue > Tissue Shape`) |
| `Runtime/JiggleTissueBehaviour.cs` | Reads the torso frame's pose and advances the physics. It also drives bones and draws the gizmos |
| `Runtime/JiggleTissueRenderer.cs` | Passes the physics state to the materials (MaterialPropertyBlock) and computes the volume correction |
| `Shaders/JiggleTissueCore.hlsl` | The GPU version of `TissueWarp.cs`, line for line |
| `Shaders/JiggleTissueDeform.cginc` | `JiggleTissueDeform(vertex, normal, tangent, color)` and `JiggleTissueDeformEx(…, uv2, uv3)`, to call from a vertex function |
| `Shaders/JiggleTissueStandard.shader` | A Standard surface shader with the deformation built in (shadows deform too) |
| `Shaders/JiggleTissueVolume.compute` | The volume correction over the shape's quadrature points. It writes the result to a 2×1 texture |

The inspector tooltips and the demo's panel are in Japanese.

## Demo

`unity/JiggleTissueDemo` is a Unity 2022.3 project. It references this package from `Packages/manifest.json` (`file:../../JiggleTissue`).

- On first open, the project reads the two body models from `index.html` and builds the scene. Press Play to run it.
  - The meshes, shapes, materials and scene go to `Assets/Demo/Generated/`. Git ignores this folder: it is built from `index.html`.
  - To rebuild, use the menu items `JiggleTissue/Import Models from index.html` and `JiggleTissue/Build Demo Scene`.
- The panel on the right has the same controls as `index.html`:
  - **Motion**: still, walk, run, repeated jumps, side steps, forward/back, bow, jump (Space), shake, slow (×0.25), pause. Keys 1–7 also select a motion.
  - **View**: front, angled, side, auto-rotate.
  - **Display**: solid, wireframe, overlay (2 cm grid on the torso, latitude/longitude lines on the breasts). "Show masses and springs" draws the masses, rest positions (white circles), ligaments and anchors (squares, green to red with tension).
  - **Model**: CK_Torso_Clothed or CK_Torso_Fold_Inner_Rounded. The choice is saved.
  - **Support presets**: high (3.6 Hz, ζ 0.75), standard (2.0 Hz, ζ 0.5), soft (1.5 Hz, ζ 0.25).
  - **Parameters**: natural frequency, damping, tempo, bow angle, the strength of the three ligaments, and the axial stiffness of the links between masses.
  - **Control points**: move the three ligament anchors and the three mass rest positions by ±5 cm (mirrored left/right). With "Show masses and springs" on, you can also drag them on screen.
  - **Measurements**: peak-to-peak motion of the front mass over the last 2 s, natural frequency after size scaling, peak torso acceleration, and upper ligament tension.
- Mouse: drag to rotate the view, scroll to zoom, Shift+drag or right-drag to move the body (it springs back on release).

## Use in your own project

1. Copy the `JiggleTissue` folder under `Assets/`, or add it as a local package.
2. Create an empty GameObject (the torso frame) as a child of the chest bone.
   - Orientation: +x is the character's right, +y up, +z forward.
   - Origin: on the body's midline at chest height, where the model's origin was when the shape was measured.
3. Add `JiggleTissueBehaviour` to the torso frame.
   - Set `shape` to a `TissueShapeAsset`. Without one, it uses the values of CK_Torso_Clothed.
   - Move the frame until the scene-view gizmo (rest-shape ellipsoids, masses, ligaments) lines up with the character's chest.
   - Set stiffness, damping and ligaments in the inspector.
4. Set the body mesh's material to `JiggleTissue/Standard`. In your own shader, call `JiggleTissueDeform` (or `JiggleTissueDeformEx` for mesh masks) at the start of the vertex function, use `#pragma target 4.5`, and call it in the shadow pass too.
5. Add `JiggleTissueRenderer` to any GameObject and set:
   - `tissue`: the Behaviour from step 3
   - `renderers`: the meshes to deform
   - `volumeCompute`: `JiggleTissueVolume.compute`
   - `shapeScale`: how much to scale the simulation's shape (the dimensions of the model it was measured on) to fit the character

To drive bones, put the breast bones in `Right/Left Node Bones` of `JiggleTissueBehaviour` (chest wall, middle, front).
`GetDisplacement(side, node)` returns the displacement (torso-frame coordinates, metres).

### Shape

`TissueShapeAsset` holds:

| Field | Meaning |
|---|---|
| `centroid` | Breast centroid on the +x side (simulation coordinates, x = the character's left, m) |
| `extentPositive`, `extentNegative` | Extents of the rest-shape ellipsoid from the centroid, on the + and − side of each axis (gizmo and rest-shape masks) |
| `chestWallZ`, `frontZ` | Depth of the chest wall and of the front of the breast |
| `volume` | Volume of one breast (cm³). The natural frequency scales with size = ∛(volume / 731) |
| `quadrature` | Volume quadrature points (x, y, z in m; weight in m³), for the volume correction, at most 512. Without them, an 8³ grid over the ellipsoid is used |

The demo's importer (`Assets/Demo/Editor/DemoModelImporter.cs`) creates these assets from `index.html`.

### Masks (which vertices move with the breast)

`Mask Source` on the material selects where the masks come from:

- **Mesh UV2 UV3** (the demo): each vertex carries its own masks, as in `index.html`. UV2 = (mask gradient xyz, mask) of the right side, UV3 = the same for the left side, in object space. The gradient is the mask's surface gradient. It gives the deformed normals at the edge of the mask.
- **Rest Shape**: the masks are computed from the rest-shape ellipsoid. These material values control them:

| Property | Meaning |
|---|---|
| `Mask Expand` | How far outside the rest-shape ellipsoid vertices follow fully (simulation m) |
| `Mask Blend` | Width of the fade from 1 to 0. Default 0.04 |
| `Multiply Mask By Vertex Color R` | Multiplies the mask by vertex colour R, to paint the region by hand |

Where the two sides overlap in the cleavage, the displacements are combined as a union, not a sum. The weights are w₀ = m₀(1 − m₁/2) and w₁ = m₁(1 − m₀/2). Where only one side applies, the vertex follows that mask. Where both are 1, it moves with the average of the two sides.

### Volume correction

As in `index.html`, the deformed volume is integrated and the cross-section is corrected.

- GPU (default): a compute shader computes both sides every frame. Nothing is read back to the CPU.
- CPU: used when `volumeCompute` is not set or compute shaders are unavailable. It uses the shape's quadrature points with 3 iterations by default (`index.html` uses 5). The difference is |Δw| ≤ 0.01.

## Cost

- Physics:
  - Editor (Mono): 4.0 µs per substep (both sides). That is about 134 µs per 60 fps frame at 2000 Hz, or 67 µs at 1000 Hz.
  - .NET 7: 0.8 µs per substep. IL2CPP builds should be close to this.
- Vertex deformation: only vertices with a mask run the forward map (3 Newton steps per side). Other vertices skip it.
- Volume correction (GPU): one dispatch per frame. The CPU fallback takes about 1 ms per side in the editor.

## Verification

The tools are in `tools/` of the repository. Run them from the repository root.

```powershell
node tools/record_reference.mjs
```

```powershell
node tools/record_warp.mjs
```

```powershell
dotnet run -c Release --project tools/compare -- tools/out
```

```powershell
dotnet build tools/unitycheck
```

```powershell
powershell -ExecutionPolicy Bypass -File tools/unity_verify.ps1 -Project <empty folder>
```

- **`record_reference.mjs` / `record_warp.mjs`** cut the code out of `index.html` as is, run it in Node and write reference data to `tools/out/`.
  - Physics: two configurations (CK_Torso_Clothed with the default settings, CK_Torso_Fold_Inner_Rounded with other settings) × 9 motions (still, walk, run, jump, sway, bow and others).
  - Shape: `restCoord` and the volume correction for random inputs, for both models.
- **`compare`** (.NET 7):
  - Physics: replayed with the same steps, the port matches to 3.5e-15 m.
  - Coordinate conversion between the simulation and Unity.
  - Displacement field: `TissueWarp` matches `index.html` to 1e-15.
  - Normals: against a numerical Jacobian, max 0.15°.
  - Mesh masks give the same result as rest-shape masks where they agree.
  - Deep bow: the forward map stays solvable (Newton residual 0.0013 mm).
- **`compare -- tools/out mesh`** with **`tools/check_mesh_browser.js`**: both models deformed at 10 recorded moments, by C# and by the vertex shader of `index.html` in the browser (see the comments in the script). Position max 0.0002 mm, normal max 0.19°.
- **`unitycheck`** checks that the runtime compiles against `UnityEngine.CoreModule.dll`.
- **`unity_verify.ps1`** (Unity 2022.3, D3D11):
  - GPU vertex deformation vs C#, all vertices of both models × 460 frames of large motions: position max 0.0009 mm, normal 99.9th percentile 0.13°, max 0.55°, no NaN.
  - The material path (`JiggleTissueDeformEx` with a turned torso frame, a shape scale of 0.85 and a scaled, turned body) vs C#: position max 0.0006 mm, normal max 0.17°.
  - GPU volume correction vs C#: 4.5e-6.
  - Shaders compile without errors.
  - Back faces seen from three views over all motions (every 20 ms): at most 6 pixels of 256² in a frame (reported, not asserted).
