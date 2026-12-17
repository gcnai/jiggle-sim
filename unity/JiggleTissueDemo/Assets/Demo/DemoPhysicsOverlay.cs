// Demo: index.html's "質点とバネを表示" overlay, drawn on top of the image with GL lines: nodes (filled circles,
// sized by mass), their rest positions (white circles), the chain between them, and the Cooper's ligaments from
// their attachments (squares), coloured by tension (green → red, grey when slack).
// The rest positions and the attachments can be dragged in the plane facing the camera, as in index.html.
using JiggleTissue;
using UnityEngine;

[RequireComponent(typeof(Camera))]
public class DemoPhysicsOverlay : MonoBehaviour
{
    public JiggleTissueBehaviour tissue;
    public bool show;

    /// <summary>Point kinds: 0 upper / 1 septum / 2 fold attachment, 3 base / 4 middle / 5 front node rest position.</summary>
    public int Hover { get; private set; } = -1;
    public int Selected { get; set; } = 0;

    Camera cam;
    Material mat;
    int dragKind = -1, dragSide; Vector3 dragStartAdj, dragStartMouse; float dragDepth;

    void Awake() { Init(); }

    void Init()
    {
        if (mat) return;
        cam = GetComponent<Camera>();
        mat = new Material(Shader.Find("Hidden/Internal-Colored")) { hideFlags = HideFlags.HideAndDontSave };
        mat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
        mat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
        mat.SetInt("_Cull", (int)UnityEngine.Rendering.CullMode.Off);
        mat.SetInt("_ZWrite", 0);
        mat.SetInt("_ZTest", (int)UnityEngine.Rendering.CompareFunction.Always);
    }

    void OnDestroy() { if (mat) DestroyImmediate(mat); }

    TissueSim Sim => tissue.Simulation;
    Transform Frame => tissue.TorsoFrame;
    Vector3 World(V3 simLocal) => Frame.TransformPoint(JiggleTissueBehaviour.ToUnity(simLocal));

    /// <summary>World position of a draggable point of side index si (0 = character's right).</summary>
    public Vector3 PointWorld(int si, int kind)
    {
        var b = Sim.B[si];
        return kind < 3 ? World(b.anchPt[kind]) : World(Sim.NodeRest(b.s, kind - 3));
    }

    public Vector3 GetOffset(int kind) => kind switch
    {
        0 => tissue.upperAttachment, 1 => tissue.septumAttachment, 2 => tissue.foldAttachment,
        3 => tissue.baseNodeOffset, 4 => tissue.middleNodeOffset, _ => tissue.frontNodeOffset
    };
    public void SetOffset(int kind, Vector3 v)
    {
        float l = (float)TissueSim.ANCH_LIM;
        v = new Vector3(Mathf.Clamp(v.x, -l, l), Mathf.Clamp(v.y, -l, l), Mathf.Clamp(v.z, -l, l));
        switch (kind)
        {
            case 0: tissue.upperAttachment = v; break; case 1: tissue.septumAttachment = v; break; case 2: tissue.foldAttachment = v; break;
            case 3: tissue.baseNodeOffset = v; break; case 4: tissue.middleNodeOffset = v; break; default: tissue.frontNodeOffset = v; break;
        }
    }

    /// <summary>Nearest draggable point within 14 px of the mouse (GUI y down → screen y up handled here).</summary>
    public bool Pick(Vector2 mouse, out int side, out int kind)
    {
        side = kind = -1;
        if (!show || !tissue || !Sim.B[0].init) return false;
        float best = 14f;
        for (int si = 0; si < 2; si++)
            for (int k = 0; k < 6; k++)
            {
                Vector3 sp = cam.WorldToScreenPoint(PointWorld(si, k));
                if (sp.z <= 0) continue;
                float d = Vector2.Distance(mouse, new Vector2(sp.x, sp.y));
                if (d < best) { best = d; side = si; kind = k; }
            }
        return kind >= 0;
    }

    public void UpdateHover(Vector2 mouse) { Hover = Pick(mouse, out _, out int k) ? k : -1; }

    public bool BeginDrag(Vector2 mouse)
    {
        if (!Pick(mouse, out int si, out int k)) return false;
        dragKind = k; dragSide = si; Selected = k;
        dragStartAdj = GetOffset(k); dragStartMouse = mouse;
        dragDepth = cam.WorldToScreenPoint(PointWorld(si, k)).z;
        return true;
    }

    public bool Dragging => dragKind >= 0;
    public void EndDrag() { dragKind = -1; }

    public void Drag(Vector2 mouse)
    {
        if (dragKind < 0) return;
        // world per pixel at the point's depth; move in the plane facing the camera
        float m = 2f * dragDepth * Mathf.Tan(cam.fieldOfView * 0.5f * Mathf.Deg2Rad) / Screen.height;
        Vector2 d = mouse - (Vector2)dragStartMouse;
        Vector3 dw = (transform.right * d.x + transform.up * d.y) * m;
        Vector3 dl = Frame.InverseTransformDirection(dw);          // torso frame, Unity axes (x = character's right)
        int s = Sim.B[dragSide].s;
        // offsets are (outward, up, forward) and mirrored per side: outward = s · x_sim = −s · x_unity
        SetOffset(dragKind, dragStartAdj + new Vector3(-s * dl.x, dl.y, dl.z));
    }

    // ---------- drawing ----------
    void OnPostRender() { DrawGL(); }

    /// <summary>Draw the overlay into the current render target with this camera's matrices.</summary>
    public void DrawGL()
    {
        if (!show || !tissue || !Sim.B[0].init) return;
        Init();
        mat.SetPass(0);
        GL.PushMatrix();
        GL.LoadProjectionMatrix(cam.projectionMatrix);
        GL.modelview = cam.worldToCameraMatrix;
        var sim = Sim;
        for (int si = 0; si < 2; si++)
        {
            var b = sim.B[si];
            var nodes = new Vector3[3];
            for (int i = 0; i < 3; i++) nodes[i] = World(sim.NodeRest(b.s, i) + b.n[i].u);
            // chain wall → base → middle → front
            Line(World(sim.NodeRest(b.s, 0)), nodes[0], new Color(1f, 0.78f, 0.35f, 0.5f));
            Line(nodes[0], nodes[1], new Color(1f, 0.78f, 0.35f)); Line(nodes[1], nodes[2], new Color(1f, 0.78f, 0.35f));
            // ligaments
            foreach (var l in b.lig)
            {
                if (l.kt <= 0) continue;
                float ref0 = (float)(l.Treq > 0 ? l.Treq : 0.15 * TissueSim.NODE_M[l.node] * TissueSim.G);
                float r = (float)l.T / ref0;
                var c = l.T <= 1e-6 ? new Color(0.63f, 0.67f, 0.73f) : Color.Lerp(new Color(0.47f, 0.86f, 0.35f), new Color(1f, 0.2f, 0.2f), Mathf.Clamp01(r / 2.5f));
                Line(World(l.A), nodes[l.node], c);
            }
            // attachments (squares) and rest positions (white circles): highlighted when selected / hovered
            for (int k = 0; k < 3; k++)
            {
                var col = k == Selected ? new Color(0.3f, 0.75f, 1f) : k == Hover ? Color.white : new Color(0.85f, 0.9f, 1f, 0.85f);
                Square(World(b.anchPt[k]), 0.006f, col);
            }
            for (int i = 0; i < 3; i++)
            {
                var col = i + 3 == Selected ? new Color(0.3f, 0.75f, 1f) : i + 3 == Hover ? Color.white : new Color(1f, 1f, 1f, 0.85f);
                Circle(World(sim.NodeRest(b.s, i)), 0.006f, col, false);
                var nc = i == 0 ? new Color(1f, 0.48f, 0.27f) : i == 1 ? new Color(1f, 0.69f, 0.13f) : new Color(1f, 0.88f, 0.4f);
                Circle(nodes[i], 0.004f + 0.009f * (float)TissueSim.NODE_M[i], nc, true);
            }
        }
        GL.PopMatrix();
    }

    static void Line(Vector3 a, Vector3 b, Color c)
    {
        GL.Begin(GL.LINES); GL.Color(c); GL.Vertex(a); GL.Vertex(b); GL.End();
    }

    void Circle(Vector3 p, float r, Color c, bool filled)
    {
        Vector3 ax = transform.right * r, ay = transform.up * r;
        const int N = 20;
        if (filled)
        {
            GL.Begin(GL.TRIANGLES); GL.Color(c);
            for (int i = 0; i < N; i++)
            {
                float a0 = i * Mathf.PI * 2 / N, a1 = (i + 1) * Mathf.PI * 2 / N;
                GL.Vertex(p); GL.Vertex(p + ax * Mathf.Cos(a0) + ay * Mathf.Sin(a0)); GL.Vertex(p + ax * Mathf.Cos(a1) + ay * Mathf.Sin(a1));
            }
            GL.End();
        }
        GL.Begin(GL.LINES); GL.Color(filled ? new Color(0.2f, 0.12f, 0.05f) : c);
        for (int i = 0; i < N; i++)
        {
            float a0 = i * Mathf.PI * 2 / N, a1 = (i + 1) * Mathf.PI * 2 / N;
            GL.Vertex(p + ax * Mathf.Cos(a0) + ay * Mathf.Sin(a0)); GL.Vertex(p + ax * Mathf.Cos(a1) + ay * Mathf.Sin(a1));
        }
        GL.End();
    }

    void Square(Vector3 p, float r, Color c)
    {
        Vector3 ax = transform.right * r, ay = transform.up * r;
        GL.Begin(GL.QUADS); GL.Color(c);
        GL.Vertex(p - ax - ay); GL.Vertex(p + ax - ay); GL.Vertex(p + ax + ay); GL.Vertex(p - ax + ay);
        GL.End();
    }
}
