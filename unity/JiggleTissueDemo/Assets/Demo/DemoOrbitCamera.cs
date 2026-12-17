// Demo: the camera and the mouse, as in index.html.
//   drag: turn the view          wheel: zoom
//   Shift + drag or right drag: move the body (hand drag; it springs back when released)
//   with "質点とバネを表示": drag a white circle / square to move that rest position / ligament attachment
// Angles follow index.html (radians; yaw 0 = in front, + = toward the character's left; pitch + = from above).
using JiggleTissue;
using UnityEngine;

public class DemoOrbitCamera : MonoBehaviour
{
    public Transform target;
    public DemoMotion motion;
    public DemoPhysicsOverlay overlay;
    public Vector3 targetOffset = new Vector3(0f, 0.012f, 0.054f);
    public float distance = 1.1f;
    [Tooltip("index.html の yaw（ラジアン）。斜め 0.6、横 π/2")]
    public float yaw = 0.6f;
    public float pitch = 0.1f;
    public bool spin;
    [Tooltip("ターゲットの上下動に追従する（オフにすると跳ぶ高さが見える）")]
    public bool followVertical = true;

    /// <summary>Screen area (GUI coordinates) where the mouse belongs to the panel, not the view.</summary>
    public Rect blockedRect;
    /// <summary>Horizontal shift of the image centre (pixels, + = right), e.g. to keep the body clear of the panel.</summary>
    public float screenShift;

    float tyaw, tpitch;
    Vector3 pivot; bool hasPivot;
    enum DragKind { None, View, Body, Point }
    DragKind drag;
    Vector2 dragStart; float yaw0, pitch0; V3 body0;

    void Start() { tyaw = yaw; tpitch = pitch; }

    public void SetView(float y, float p)
    {
        float twoPi = Mathf.PI * 2;
        tyaw = y + Mathf.Round((tyaw - y) / twoPi) * twoPi; tpitch = p; spin = false;
    }

    void LateUpdate()
    {
        Vector2 mouse = Input.mousePosition;
        bool overPanel = blockedRect.Contains(new Vector2(mouse.x, Screen.height - mouse.y));
        if (drag == DragKind.None && !overPanel)
        {
            bool shift = Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift);
            if (Input.GetMouseButtonDown(1) || (Input.GetMouseButtonDown(0) && shift)) StartBody(mouse);
            else if (Input.GetMouseButtonDown(0))
            {
                if (overlay && overlay.show && overlay.BeginDrag(mouse)) drag = DragKind.Point;
                else { drag = DragKind.View; dragStart = mouse; yaw0 = tyaw; pitch0 = tpitch; }
            }
            if (!overPanel) distance = Mathf.Clamp(distance * Mathf.Exp(-Input.mouseScrollDelta.y * 0.1f), 0.6f, 3f);
        }
        if (drag != DragKind.None && !Input.GetMouseButton(0) && !Input.GetMouseButton(1))
        {
            if (drag == DragKind.Body && motion) motion.DragActive = false;
            if (drag == DragKind.Point && overlay) overlay.EndDrag();
            drag = DragKind.None;
        }
        Vector2 d = mouse - dragStart;
        switch (drag)
        {
            case DragKind.View:
                tyaw = yaw0 - d.x * 0.008f;
                tpitch = Mathf.Clamp(pitch0 - d.y * 0.006f, -0.15f, 1.0f);
                spin = false;
                break;
            case DragKind.Body:
                if (motion)
                {
                    // world per pixel at the distance of the view; Unity → simulation axes: mirror x
                    var cam = GetComponent<Camera>();
                    float m = 2f * distance * Mathf.Tan(cam.fieldOfView * 0.5f * Mathf.Deg2Rad) / Screen.height;
                    Vector3 w = Quaternion.Inverse(motion.BaseRot) * ((transform.right * d.x + transform.up * d.y) * m);
                    motion.SetDragTarget(body0 + new V3(-w.x, w.y, w.z));
                }
                break;
            case DragKind.Point:
                overlay.Drag(mouse);
                break;
        }
        if (overlay && drag == DragKind.None) overlay.UpdateHover(mouse);
        if (spin) tyaw += Time.unscaledDeltaTime * 0.35f;
        float k = 1f - Mathf.Exp(-Time.unscaledDeltaTime * 10f);
        yaw += (tyaw - yaw) * k; pitch += (tpitch - pitch) * k;
        Place();
    }

    void StartBody(Vector2 mouse)
    {
        if (!motion) return;
        drag = DragKind.Body; dragStart = mouse;
        body0 = motion.DragPosition;
        motion.SetDragTarget(body0);
        motion.DragActive = true;
    }

    public void Place()
    {
        if (target)
        {
            Vector3 p = target.position + targetOffset;
            pivot = new Vector3(p.x, followVertical || !hasPivot ? p.y : pivot.y, p.z);
            hasPivot = true;
        }
        // index.html: camera at (sin yaw cos pitch, sin pitch, cos yaw cos pitch) in simulation axes (x = character's
        // left) → Unity x = −sim x
        var dir = new Vector3(-Mathf.Sin(yaw) * Mathf.Cos(pitch), Mathf.Sin(pitch), Mathf.Cos(yaw) * Mathf.Cos(pitch));
        transform.position = pivot + dir * distance;
        transform.rotation = Quaternion.LookRotation(-dir, Vector3.up);
        var cam = GetComponent<Camera>();
        cam.ResetProjectionMatrix();
        if (screenShift != 0 && Screen.width > 0)
        {
            var p = cam.projectionMatrix;
            p.m02 = -2f * screenShift / Screen.width;   // clip x += m02·z_view with z_view = −depth: shifts by 2·shift/width in NDC
            cam.projectionMatrix = p;
        }
    }
}
