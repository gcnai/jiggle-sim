# jiggle-sim

**English** · [日本語](README.ja.md) · [简体中文](README.zh-CN.md) · [繁體中文](README.zh-TW.md) · [Português](README.pt-PT.md) · [Español](README.es.md) · [한국어](README.ko.md)

This 3D simulator models breast tissue (fat and glandular tissue) as a viscoelastic material supported by skin and ligaments attached to the chest wall.

## Getting started

Open `index.html` directly in a WebGL browser. Everything runs in this one file without external libraries. English is the default. Use **Language** to switch languages. The browser remembers your choice.

[User guide and physics model](docs/guide.md)

## Controls

- Drag to rotate the view. Scroll to zoom.
- Hold `Shift` and drag, or drag with the right mouse button, to move the torso. Press `Space` to jump.
- Use the panel to choose a motion (walking, running or bending forward), change the view, display or model, and adjust the ligaments and masses.

## Physics model

- Each spring uses a standard linear solid. A slow creep component relaxes over about 1.5 s, and stiffness increases with strain rate.
- The upper, septal and inframammary ligaments carry only tension and follow a J-shaped force curve. The browser saves the anchor positions.
- Each side has three masses, at the chest wall, in the middle and at the front.
- Each frame, numerical integration measures the rendered volume. The simulation adjusts the cross section to restore the resting volume.

Choose a mesh under **Model**. The browser saves the selection. In the first model, fabric spans the gap between the breasts.

- **No cleavage**
- **With cleavage**

Blender’s QuadriFlow remeshes each original model to about 13,000 vertices. Both meshes are embedded in `index.html`.

A displacement field moves the breast vertices while keeping the skin continuous where it joins the torso. Breast volume measured from the mesh determines mass and therefore oscillation frequency.

## Unity version

`unity/JiggleTissue` is a port to Unity 2022.3 (Built-in Render Pipeline). It reproduces the physics and the vertex deformation of `index.html`. `unity/JiggleTissueDemo` is a demo project with the same panel and both models. The tools in `tools/` check the port against `index.html`.

[Unity package documentation](unity/JiggleTissue/README.md) (in English)

## License

[MIT](LICENSE)
