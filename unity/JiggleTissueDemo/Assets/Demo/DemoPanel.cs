// Demo: index.html's side panel — motions, view, display, model, support presets, the parameters, the attachment /
// rest-position offsets and the measurements (last 2 s, front node of side 0, peak to peak).
// Keys as in index.html: Space = one jump; also 1–7 = the motions.
using System.Collections.Generic;
using JiggleTissue;
using UnityEngine;

[DefaultExecutionOrder(10020)]   // after JiggleTissueBehaviour: the measurements see this frame's step
public class DemoPanel : MonoBehaviour
{
    public DemoMotion motion;
    public JiggleTissueBehaviour tissue;
    public JiggleTissueRenderer tissueRenderer;
    public DemoModelSwitch models;
    public DemoOrbitCamera orbit;
    public DemoPhysicsOverlay overlay;
    public Renderer body;
    public bool showPanel = true;
    public float width = 310f;

    int display;          // 0 normal, 1 wireframe, 2 overlay
    bool slow, paused;
    Vector2 scroll;
    Material bodyMat;
    Color background;

    struct Sample { public float t; public Vector3 u; public float lt; public float acc; }
    readonly List<Sample> hist = new List<Sample>();

    static readonly (DemoMotion.Mode m, string label)[] Modes =
    {
        (DemoMotion.Mode.Idle, "静止"), (DemoMotion.Mode.Walk, "ウォーキング"), (DemoMotion.Mode.Run, "ランニング"),
        (DemoMotion.Mode.Jump, "連続ジャンプ"), (DemoMotion.Mode.Sway, "左右ステップ"), (DemoMotion.Mode.Surge, "前後ステップ"),
        (DemoMotion.Mode.Bow, "お辞儀"),
    };
    static readonly string[] PointNames = { "上部", "隔壁（奥）", "乳房下", "胸壁側", "中間", "前面" };

    GUIStyle h1, h2, sub, small, valueStyle, statBig;

    void Start()
    {
        if (body) { bodyMat = body.material; }   // instance: the display mode is a per-object setting
        if (orbit) background = orbit.GetComponent<Camera>().backgroundColor;
    }

    void OnDisable() { Time.timeScale = 1f; }

    void Update()
    {
        if (orbit)
        {
            orbit.blockedRect = showPanel ? new Rect(Screen.width - width, 0, width, Screen.height) : default;
            orbit.screenShift = showPanel ? -width / 2 : 0;   // centre the body in the part of the screen left of the panel
        }
        if (Input.GetKeyDown(KeyCode.Space)) motion.JumpOnce();
        for (int i = 0; i < Modes.Length; i++) if (Input.GetKeyDown(KeyCode.Alpha1 + i)) motion.SetMode(Modes[i].m);
        Time.timeScale = paused ? 0f : slow ? 0.25f : 1f;
    }

    void LateUpdate()
    {
        if (!tissue || Time.deltaTime <= 0) return;
        var sim = tissue.Simulation;
        if (!sim.B[0].init) return;
        var b = sim.B[0];
        float lt = 0;
        if (b.lig.Length >= 2 && b.lig[0].Treq + b.lig[1].Treq > 0) lt = (float)((b.lig[0].T + b.lig[1].T) / (b.lig[0].Treq + b.lig[1].Treq));
        var u = b.n[2].u;
        hist.Add(new Sample { t = Time.time, u = new Vector3((float)u.x, (float)u.y, (float)u.z), lt = lt, acc = (float)motion.TorsoAcceleration });
        while (hist.Count > 0 && hist[0].t < Time.time - 2f) hist.RemoveAt(0);
    }

    void Styles()
    {
        if (h1 != null) return;
        h1 = new GUIStyle(GUI.skin.label) { fontSize = 16, fontStyle = FontStyle.Bold, wordWrap = true };
        h2 = new GUIStyle(GUI.skin.label) { fontSize = 12, fontStyle = FontStyle.Bold, normal = { textColor = new Color(0.7f, 0.75f, 0.82f) } };
        sub = new GUIStyle(GUI.skin.label) { fontSize = 11, wordWrap = true, normal = { textColor = new Color(0.72f, 0.75f, 0.8f) } };
        small = new GUIStyle(GUI.skin.label) { fontSize = 11, normal = { textColor = new Color(0.72f, 0.75f, 0.8f) } };
        valueStyle = new GUIStyle(GUI.skin.label) { alignment = TextAnchor.MiddleRight };
        statBig = new GUIStyle(GUI.skin.label) { fontSize = 15, fontStyle = FontStyle.Bold };
    }

    bool Tog(bool on, string label)
    {
        var bg = GUI.backgroundColor;
        if (on) GUI.backgroundColor = new Color(0.35f, 0.7f, 1f);   // selected buttons stand out, as in index.html
        bool r = GUILayout.Toggle(on, label, GUI.skin.button, GUILayout.MinWidth(0));
        GUI.backgroundColor = bg;
        return r;
    }

    float Slider(string label, string value, float v, float min, float max, float step)
    {
        GUILayout.BeginHorizontal(); GUILayout.Label(label); GUILayout.FlexibleSpace(); GUILayout.Label(value, valueStyle); GUILayout.EndHorizontal();
        float r = GUILayout.HorizontalSlider(v, min, max);
        if (r != v) r = Mathf.Round(r / step) * step;
        GUILayout.Space(4);
        return r;
    }

    static string Lig(float v) => v <= 0 ? "なし" : $"×{v:0.00}";

    void OnGUI()
    {
        if (!showPanel || !tissue) return;
        Styles();
        var area = new Rect(Screen.width - width, 0, width, Screen.height);
        GUI.Box(area, GUIContent.none);
        GUI.Box(area, GUIContent.none);
        GUILayout.BeginArea(new Rect(area.x + 8, area.y + 6, area.width - 12, area.height - 10));
        scroll = GUILayout.BeginScrollView(scroll);

        GUILayout.Label("揺れ物理シミュレーション 3D（Unity）", h1);
        GUILayout.Label("胸部の軟組織を、皮膚と靭帯で胸壁に支えられた粘弾性体として計算しています（index.html と同じ物理）。", sub);

        // ---- motion
        GUILayout.Label("動き", h2);
        for (int i = 0; i < Modes.Length; i += 2)
        {
            GUILayout.BeginHorizontal();
            for (int j = i; j < i + 2; j++)
            {
                if (j < Modes.Length) { if (Tog(motion.mode == Modes[j].m, Modes[j].label) && motion.mode != Modes[j].m) motion.SetMode(Modes[j].m); }
                else if (GUILayout.Button("ジャンプ（Space）", GUILayout.MinWidth(0))) motion.JumpOnce();
            }
            GUILayout.EndHorizontal();
        }
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("揺さぶる", GUILayout.MinWidth(0))) motion.Shake();
        slow = Tog(slow, "スロー");
        paused = Tog(paused, paused ? "再開" : "一時停止");
        GUILayout.EndHorizontal();

        // ---- view
        GUILayout.Label("視点", h2);
        if (orbit)
        {
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("正面", GUILayout.MinWidth(0))) orbit.SetView(0f, 0.08f);
            if (GUILayout.Button("斜め", GUILayout.MinWidth(0))) orbit.SetView(0.6f, 0.1f);
            if (GUILayout.Button("横", GUILayout.MinWidth(0))) orbit.SetView(Mathf.PI / 2, 0.06f);
            GUILayout.EndHorizontal();
            orbit.spin = Tog(orbit.spin, "自動回転");
        }

        // ---- display
        GUILayout.Label("表示", h2);
        GUILayout.BeginHorizontal();
        string[] dn = { "通常", "ワイヤー", "重ね表示" };
        for (int i = 0; i < 3; i++) if (Tog(display == i, dn[i]) && display != i) display = i;
        GUILayout.EndHorizontal();
        if (bodyMat) bodyMat.SetFloat("_DemoDisplay", display);
        if (orbit) orbit.GetComponent<Camera>().backgroundColor = display == 1 ? new Color(0.06f, 0.08f, 0.12f) : background;
        if (overlay) overlay.show = Tog(overlay.show, "質点とバネを表示");
        if (tissueRenderer) tissueRenderer.enabled = !Tog(!tissueRenderer.enabled, "揺れを止めて静止形状を表示");

        // ---- model
        if (models && models.models.Length > 1)
        {
            GUILayout.Label("モデル", h2);
            GUILayout.BeginHorizontal();
            for (int i = 0; i < models.models.Length; i++)
                if (Tog(models.Current == i, models.models[i].label) && models.Current != i) models.Select(i);
            GUILayout.EndHorizontal();
        }

        // ---- presets
        GUILayout.Label("サポート（プリセット）", h2);
        GUILayout.BeginHorizontal();
        (string n, float f, float z)[] presets = { ("ハイ", 3.6f, 0.75f), ("標準", 2.0f, 0.5f), ("ソフト", 1.5f, 0.25f) };
        foreach (var p in presets)
        {
            bool on = Mathf.Abs(tissue.frequency - p.f) < 1e-3f && Mathf.Abs(tissue.damping - p.z) < 1e-3f;
            if (Tog(on, p.n) && !on) { tissue.frequency = p.f; tissue.damping = p.z; }
        }
        GUILayout.EndHorizontal();

        // ---- parameters
        GUILayout.Label("パラメータ", h2);
        tissue.frequency = Slider("基本振動数", $"{tissue.frequency:0.00} Hz", tissue.frequency, 0.5f, 5f, 0.05f);
        tissue.damping = Slider("減衰（粘弾性）ζ", $"{tissue.damping:0.00}", tissue.damping, 0.1f, 2f, 0.01f);
        tissue.rippleMm = Slider("上部の波打ちの振幅", $"{tissue.rippleMm:0.0} mm", tissue.rippleMm, 0f, 18f, 0.5f);
        motion.tempo = Slider("テンポ", $"×{motion.tempo:0.00}", motion.tempo, 0.6f, 1.6f, 0.01f);
        motion.bowAngle = Slider("お辞儀の角度（−で上向きに反る）", motion.bowAngle < 0 ? $"上向き {-motion.bowAngle:0}°" : $"{motion.bowAngle:0}°", motion.bowAngle, -90f, 90f, 1f);
        tissue.ligamentUpper = Slider("上部靭帯の強さ（主に重さを支える）", Lig(tissue.ligamentUpper), tissue.ligamentUpper, 0f, 3f, 0.05f);
        tissue.ligamentSeptum = Slider("隔壁靭帯の強さ（前面を奥へ引く）", Lig(tissue.ligamentSeptum), tissue.ligamentSeptum, 0f, 3f, 0.05f);
        tissue.ligamentFold = Slider("乳房下靭帯の強さ（跳ね上がりを止める）", Lig(tissue.ligamentFold), tissue.ligamentFold, 0f, 3f, 0.05f);
        string la = $"×{tissue.linkAxial:0.00}" + (tissue.linkAxial <= 0.3f ? "（よく伸び縮み）" : tissue.linkAxial >= 0.8f ? "（ほぼ一体）" : "");
        tissue.linkAxial = Slider("質点間の伸び縮みの硬さ（横ずれ比）", la, tissue.linkAxial, 0.1f, 1f, 0.01f);

        // ---- attachments / rest positions
        if (overlay)
        {
            GUILayout.Label("支持点", h2);
            GUILayout.Label("クーパー靭帯の付着点（四角）", sub);
            GUILayout.BeginHorizontal();
            for (int k = 0; k < 3; k++) if (Tog(overlay.Selected == k, PointNames[k]) && overlay.Selected != k) overlay.Selected = k;
            GUILayout.EndHorizontal();
            GUILayout.Label("質点の静止位置（白丸）", sub);
            GUILayout.BeginHorizontal();
            for (int k = 3; k < 6; k++) if (Tog(overlay.Selected == k, PointNames[k]) && overlay.Selected != k) overlay.Selected = k;
            GUILayout.EndHorizontal();
            Vector3 a = overlay.GetOffset(overlay.Selected) * 100f;   // cm
            a.x = Slider("左右（＋＝外側）", $"{a.x:+0.0;−0.0;0.0} cm", a.x, -5f, 5f, 0.1f);
            a.y = Slider("上下（＋＝上）", $"{a.y:+0.0;−0.0;0.0} cm", a.y, -5f, 5f, 0.1f);
            a.z = Slider("前後（＋＝前）", $"{a.z:+0.0;−0.0;0.0} cm", a.z, -5f, 5f, 0.1f);
            overlay.SetOffset(overlay.Selected, a / 100f);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("この点を戻す", GUILayout.MinWidth(0))) overlay.SetOffset(overlay.Selected, Vector3.zero);
            if (GUILayout.Button("すべて戻す", GUILayout.MinWidth(0))) for (int k = 0; k < 6; k++) overlay.SetOffset(k, Vector3.zero);
            GUILayout.EndHorizontal();
            GUILayout.Label("左右対称に動きます。「質点とバネを表示」中は、画面上の四角や白丸をドラッグしても動かせます（画面に平行な面内）。四角を動かすと靭帯の向きと張り具合が、白丸を動かすと静止時の形が変わります。", sub);
        }

        // ---- measurements
        GUILayout.Label("計測（直近2秒・前面の質点, p-p）", h2);
        if (hist.Count > 0)
        {
            Vector3 lo = hist[0].u, hi = hist[0].u; float tMin = float.MaxValue, tMax = 0, aMax = 0;
            foreach (var s in hist) { lo = Vector3.Min(lo, s.u); hi = Vector3.Max(hi, s.u); tMin = Mathf.Min(tMin, s.lt); tMax = Mathf.Max(tMax, s.lt); aMax = Mathf.Max(aMax, s.acc); }
            Vector3 r = (hi - lo) * 100f;
            GUILayout.BeginHorizontal();
            Stat("上下", $"{r.y:0.0} cm"); Stat("左右", $"{r.x:0.0} cm"); Stat("前後", $"{r.z:0.0} cm");
            GUILayout.EndHorizontal();
            Row("基本振動数（サイズ補正後）", $"{tissue.Simulation.EffFreq:0.00} Hz");
            Row("体幹の最大加速度", $"{aMax / 9.81f:0.0} G");
            Row("上部靭帯の張力（静止時比）", tissue.ligamentUpper <= 0 ? "上部靭帯なし" : $"×{tMin:0.00} 〜 ×{tMax:0.00}" + (tMin < 0.02f ? "（たるみあり）" : ""));
        }
        GUILayout.Space(6);
        GUILayout.Label("ドラッグ：視点を回転　ホイール：ズーム\nShift+ドラッグ または 右ドラッグ：体を動かす", sub);
        GUILayout.EndScrollView();
        GUILayout.EndArea();
        if (paused || slow) GUI.Label(new Rect(10, Screen.height - 28, 200, 24), paused ? "一時停止中" : "スロー ×0.25", statBig);
    }

    void Stat(string label, string value)
    {
        GUILayout.BeginVertical(GUI.skin.box, GUILayout.MinWidth(0));
        GUILayout.Label(label, small); GUILayout.Label(value, statBig);
        GUILayout.EndVertical();
    }

    void Row(string label, string value)
    {
        GUILayout.BeginHorizontal(GUI.skin.box);
        GUILayout.Label(label, small); GUILayout.FlexibleSpace(); GUILayout.Label(value, statBig);
        GUILayout.EndHorizontal();
    }
}
