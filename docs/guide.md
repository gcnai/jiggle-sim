# 3D Jiggle Simulator

**English** · [日本語](guide.ja.md) · [简体中文](guide.zh-CN.md) · [繁體中文](guide.zh-TW.md) · [Português](guide.pt-PT.md) · [Español](guide.es.md) · [한국어](guide.ko.md)

[README](../README.md)

This 3D simulator models breast tissue (fat and glandular tissue) as a viscoelastic material supported by skin and ligaments attached to the chest wall.

Open `index.html` directly in a WebGL browser. Everything runs in this one file without external libraries. English is the default. Use **Language** to switch languages. The browser remembers your choice.

## Controls

- Drag to rotate the view. Scroll to zoom.
- Hold `Shift` and drag, or drag with the right mouse button, to move the torso. Press `Space` to jump.
- Use the panel to choose a motion (walking, running or bending forward), change the view, display or model, and adjust the ligaments and masses.

## Parameters

- **Bow angle** — Negative angles tilt the torso backward.
- **Strength of upper ligament** — Primarily supports the weight of the tissue.
- **Strength of septal ligament** — Pulls the front toward the chest wall.
- **Inframammary ligament strength** — Limits upward bounce.

## Control points

The two sides move symmetrically. Turn on **Show masses and springs** and drag the markers parallel to the screen.

Squares mark ligament attachments. Moving them changes direction and tension while preserving the resting shape.

White circles mark the equilibrium positions of the masses. Moving them changes the resting shape.

## Graph and measurements

The graph tracks the front mass on the left relative to the torso over 6 s. The front view traces the last 2 s. Each displacement reading is the maximum minus the minimum over those 2 s.

## Physics model

### Viscoelasticity

Each spring uses a standard linear solid. A slow creep component relaxes over about 1.5 s, and stiffness increases with strain rate.

An equilibrium spring acts in parallel with a spring and a viscous damper connected in series. Faster motion meets more resistance. Internal energy loss damps the motion within two or three cycles at the standard setting.

### Cooper’s ligaments and gravity

Gravity always points down, so posture changes how the tissue hangs. The upper ligaments point slightly inward toward the clavicle, the septal ligaments run from the chest wall to the front, and the lower ligaments attach at the fold beneath the breast.

At rest, initial tension in the upper ligaments supports about 45% of the weight. Skin and tissue support the rest. The ligaments contribute about 65% of vertical stiffness, so they go slack as the load drops near the top of a jump. The J-shaped curve starts gently as slack disappears and steepens beyond the resting length. Under compression the force drops to zero, producing different upward and downward responses.

### Creep

Alongside the fast response, a slower component has a relaxation time of about 1.5 s. During gradual posture changes, stiffness falls to about 35% without changing the oscillation frequency. Hold a bow to see the tissue gradually settle.

The ribs resist motion toward the chest wall. Away from it, only skin and ligaments pull back. Strain-rate stiffening increases resistance to fast, large movements from the settled position, limiting bounce during running and jumping while allowing slow sagging.

### Coupled masses

Each side has three masses, at the chest wall, in the middle and at the front.

Motion reaches the front last, so deformation travels like a wave. Links deform more easily along their axis than in shear. Adjust **Axial/shear stiffness ratio** to change this balance. The tissue can stretch or compress to about half its original length.

### Upper surface ripple

Select Side, Repeated jumps and Slow to see the changing upper contour. On each side, the difference in vertical velocity between the front and chest-wall masses drives a pulse along the upper slope. The attachment moves up and forward slightly later than the front. Motion tapers above the attachment and fades as relative motion stops. Upper ripple amplitude sets the cap from 0 to 18 mm in 0.5 mm steps, even while paused. The default is 9 mm. Set it to zero to disable only the ripple. Two 32 ms filter stages control the delay. This surface effect runs after volume correction, so the volume estimate below excludes it.

### Volume conservation

The model treats fat as nearly incompressible. As tissue extends forward, its cross section narrows. The initial correction is halved because the skin keeps the base wide. A second correction adjusts cross-sectional width without changing length along the stretch. Volume stays within about 0.3% of the resting value during vertical motion. The shape becomes long and thin when stretched and short and wide when compressed.

Each frame, numerical integration measures the rendered volume. The simulation adjusts the cross section to restore the resting volume.

### Resting shape

Choose a mesh under **Model**. The browser saves the selection. In the first model, fabric spans the gap between the breasts.

- **No cleavage**
- **With cleavage**

Blender’s QuadriFlow remeshes each original model to about 13,000 vertices. Both meshes are embedded in `index.html`.

A displacement field moves the breast vertices while keeping the skin continuous where it joins the torso. Breast volume measured from the mesh determines mass and therefore oscillation frequency.

### Lying on the back

Only the mass nearest the chest wall rests directly on the ribs. The other two compress the fat between them and the wall, so they meet less resistance. The chest wall curves toward the armpits, directing part of gravity outward. The tissue flattens and spreads to the sides.
