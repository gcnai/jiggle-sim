// Demo scene builder: imports the body models of index.html (DemoModelImporter), sets up the tissue components, the
// model switch, the index.html-style panel, camera and overlay, and saves Assets/Demo/Generated/JiggleTissueDemo.unity.
// Menu: JiggleTissue/Build Demo Scene.
// Everything it makes is in Assets/Demo/Generated (not in the repository): the scene is built the first time the
// project is opened.
using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using JiggleTissue;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

[InitializeOnLoad]
public static class JiggleTissueDemoBuilder
{
    const string ScenePath = DemoModelImporter.OutDir + "/JiggleTissueDemo.unity";
    const string PackageShaders = "Packages/com.jigglesim.tissue/Shaders";

    static JiggleTissueDemoBuilder()
    {
        if (Application.isBatchMode) return;
        EditorApplication.delayCall += () =>
        {
            if (SessionState.GetBool("JTDemoOpened", false)) return;
            SessionState.SetBool("JTDemoOpened", true);
            var active = EditorSceneManager.GetActiveScene();
            if (!string.IsNullOrEmpty(active.path) || active.isDirty) return;
            if (!File.Exists(ScenePath)) Build();
            else EditorSceneManager.OpenScene(ScenePath);
        };
    }

    [MenuItem("JiggleTissue/Build Demo Scene")]
    public static void Build()
    {
        var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);

        var root = new GameObject("Character");
        root.transform.position = new Vector3(0f, 1.3f, 0f);
        var frame = new GameObject("TorsoFrame"); frame.transform.SetParent(root.transform, false);
        var tissue = frame.AddComponent<JiggleTissueBehaviour>();
        tissue.drawGizmos = false;

        // the body models of index.html (meshes with their breast masks, rest shapes)
        var models = DemoModelImporter.Import();
        var mesh = models[0].mesh;
        tissue.shape = models[0].shape;

        var mat = new Material(Shader.Find("JiggleTissueDemo/Skin")) { name = "Skin" };
        mat.SetFloat("_JT_MaskSource", 1f);   // the masks of index.html, from the mesh
        AssetDatabase.DeleteAsset(DemoModelImporter.OutDir + "/Skin.mat");
        AssetDatabase.CreateAsset(mat, DemoModelImporter.OutDir + "/Skin.mat");

        var body = new GameObject("Body"); body.transform.SetParent(root.transform, false);
        body.AddComponent<MeshFilter>().sharedMesh = mesh;
        var mr = body.AddComponent<MeshRenderer>(); mr.sharedMaterial = mat;

        var rend = root.AddComponent<JiggleTissueRenderer>();
        rend.tissue = tissue; rend.renderers = new Renderer[] { mr };
        rend.volumeCompute = AssetDatabase.LoadAssetAtPath<ComputeShader>(PackageShaders + "/JiggleTissueVolume.compute");

        var motion = root.AddComponent<DemoMotion>();
        var switcher = root.AddComponent<DemoModelSwitch>();
        switcher.tissue = tissue; switcher.body = body.GetComponent<MeshFilter>();
        switcher.models = models.ConvertAll(m => new DemoModelSwitch.Entry { id = m.id, label = m.label, mesh = m.mesh, shape = m.shape, capNormal = m.capN }).ToArray();

        var cam = Camera.main;
        cam.clearFlags = CameraClearFlags.SolidColor;
        cam.backgroundColor = new Color(0.16f, 0.17f, 0.2f);
        cam.fieldOfView = 30f; cam.nearClipPlane = 0.05f;
        var orbit = cam.gameObject.AddComponent<DemoOrbitCamera>();
        var overlay = cam.gameObject.AddComponent<DemoPhysicsOverlay>();
        overlay.tissue = tissue;
        orbit.target = root.transform; orbit.motion = motion; orbit.overlay = overlay;
        orbit.Place();

        var panel = new GameObject("Panel").AddComponent<DemoPanel>();
        panel.motion = motion; panel.tissue = tissue; panel.tissueRenderer = rend; panel.models = switcher;
        panel.orbit = orbit; panel.overlay = overlay; panel.body = mr;

        var light = UnityEngine.Object.FindObjectOfType<Light>();
        light.transform.rotation = Quaternion.Euler(35f, 160f, 0f);
        light.shadows = LightShadows.Soft;
        RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
        RenderSettings.ambientLight = new Color(0.36f, 0.37f, 0.42f);

        var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
        floor.name = "Floor"; floor.transform.position = new Vector3(0f, 0.45f, 0f);
        var floorMat = new Material(Shader.Find("Standard")) { name = "Floor" };
        floorMat.color = new Color(0.3f, 0.31f, 0.34f);
        AssetDatabase.DeleteAsset(DemoModelImporter.OutDir + "/Floor.mat");
        AssetDatabase.CreateAsset(floorMat, DemoModelImporter.OutDir + "/Floor.mat");
        floor.GetComponent<MeshRenderer>().sharedMaterial = floorMat;

        EditorSceneManager.SaveScene(scene, ScenePath);
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
        AssetDatabase.SaveAssets();
        Debug.Log($"[JiggleTissue demo] scene saved: {ScenePath} ({mesh.vertexCount} vertices)");
    }

    // batch mode: build, then render a few frames of a jump to check that everything moves
    public static void BuildBatch()
    {
        try
        {
            Build();
            string png = Arg("-jtSnapshot");
            if (png != null) Snapshot(png);
            EditorApplication.Exit(0);
        }
        catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(1); }
    }

    static string Arg(string name)
    {
        var a = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(a, name);
        return i >= 0 && i + 1 < a.Length ? a[i + 1] : null;
    }

    static void Snapshot(string png)
    {
        var motion = UnityEngine.Object.FindObjectOfType<DemoMotion>();
        var tissue = UnityEngine.Object.FindObjectOfType<JiggleTissueBehaviour>();
        var rend = UnityEngine.Object.FindObjectOfType<JiggleTissueRenderer>();
        var switcher = UnityEngine.Object.FindObjectOfType<DemoModelSwitch>();
        tissue.ResetSimulation();   // creates the simulation (no Awake in edit mode)
        var stepper = (FrameStepper)typeof(JiggleTissueBehaviour).GetField("stepper", BindingFlags.NonPublic | BindingFlags.Instance).GetValue(tissue);
        var cam = Camera.main; var orbit = cam.GetComponent<DemoOrbitCamera>();
        if (Arg("-jtPitch") != null) orbit.pitch = float.Parse(Arg("-jtPitch"));   // radians, as index.html
        if (Arg("-jtYaw") != null) orbit.yaw = float.Parse(Arg("-jtYaw"));
        int display = Arg("-jtDisplay") != null ? int.Parse(Arg("-jtDisplay")) : 0;   // 0 normal, 1 wire, 2 overlay
        rend.renderers[0].sharedMaterial.SetFloat("_DemoDisplay", display);
        if (display == 1) cam.backgroundColor = new Color(0.06f, 0.08f, 0.12f);
        var overlay = cam.GetComponent<DemoPhysicsOverlay>();
        overlay.show = Arg("-jtOverlay") != null;
        // as the panel's model buttons: mesh and rest shape together
        int model = Arg("-jtModel") != null ? Array.FindIndex(switcher.models, m => m.id == Arg("-jtModel")) : 0;
        switcher.Select(Math.Max(0, model));
        if (Arg("-jtOffset") != null)   // kind,x,y,z (cm), as the panel's 支持点 sliders
        {
            var a = Arg("-jtOffset").Split(',');
            overlay.SetOffset(int.Parse(a[0]), new Vector3(float.Parse(a[1]), float.Parse(a[2]), float.Parse(a[3])) / 100f);
        }
        if (Arg("-jtLig") != null) tissue.ligamentFold = float.Parse(Arg("-jtLig"));
        var sync = typeof(JiggleTissueBehaviour).GetMethod("SyncParams", BindingFlags.NonPublic | BindingFlags.Instance);
        if (Arg("-jtCull") != null) rend.renderers[0].sharedMaterial.SetFloat("_Cull", float.Parse(Arg("-jtCull")));
        if (Arg("-jtNoShadow") != null) UnityEngine.Object.FindObjectOfType<Light>().shadows = LightShadows.None;
        if (Arg("-jtBackFaces") != null)
        {
            var dbg = new Material(Shader.Find("Hidden/JiggleTissueDemoBackFaces"));
            Shader.SetGlobalVector("_LightDir", new Vector3(-0.35f, 0.75f, 0.55f).normalized);
            Shader.SetGlobalColor("_Skin", new Color(0.89f, 0.81f, 0.73f)); Shader.SetGlobalColor("_Ambient", new Color(0.35f, 0.37f, 0.42f));
            rend.renderers[0].sharedMaterial = dbg;
        }
        const int W = 360, H = 360; const double dt = 1.0 / 60;
        var rt = new RenderTexture(W, H, 24); cam.targetTexture = rt;
        var shots = new List<(string, int)> { ("rest", 30), ("jump", 75), ("", 9), ("", 9), ("", 9), ("", 9), ("", 9), ("", 9) };
        var sheet = new Texture2D(W * 4, H * 2, TextureFormat.RGB24, false);
        var read = new Texture2D(W, H, TextureFormat.RGB24, false);
        int k = 0;
        foreach (var (what, frames) in shots)
        {
            if (what == "jump") motion.SetMode(DemoMotion.Mode.Jump);
            for (int f = 0; f < frames; f++)
            {
                motion.Tick(dt);
                sync.Invoke(tissue, null);
                var fr = tissue.TorsoFrame;
                stepper.Advance(JiggleTissueBehaviour.ToSim(fr.position), JiggleTissueBehaviour.ToSim(fr.rotation), dt);
            }
            rend.Apply(); orbit.Place();
            bool triWire = Arg("-jtTriWire") != null;   // the mesh's triangles (debug)
            if (triWire) GL.wireframe = true;
            cam.Render();
            GL.wireframe = false;
            RenderTexture.active = rt; overlay.DrawGL(); read.ReadPixels(new Rect(0, 0, W, H), 0, 0); read.Apply(); RenderTexture.active = null;
            sheet.SetPixels((k % 4) * W, (1 - k / 4) * H, W, H, read.GetPixels());
            var u = tissue.GetDisplacement(TissueSide.Left, 2);
            Debug.Log($"[JiggleTissue demo] shot {k}: torso y {fr_y(tissue):F3} m, left front node displacement ({u.x * 1000:F1}, {u.y * 1000:F1}, {u.z * 1000:F1}) mm");
            k++;
        }
        cam.targetTexture = null;
        File.WriteAllBytes(png, sheet.EncodeToPNG());
        Debug.Log($"[JiggleTissue demo] snapshot: {png}");
    }
    static float fr_y(JiggleTissueBehaviour t) => t.TorsoFrame.position.y;
}
