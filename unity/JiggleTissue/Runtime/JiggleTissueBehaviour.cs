// Unity driver for TissueSim (the jiggle-sim physics, ported 1:1).
//
// Setup: put this on a "torso frame" Transform that follows the chest bone (a child of it, or the bone itself if
// its axes fit): +x = the character's right, +y = up, +z = forward, origin = the body's centre line at chest
// height, about 8 cm behind the chest wall (the simulation's torso origin; the gizmos show where the rest shape
// and the nodes land, so align the frame by eye). Its scale is ignored: the physics works in metres.
//
// Each LateUpdate (after the Animator) the frame's pose is read once, and the physics is advanced in fixed
// substeps (default 2000 Hz, like the browser version) with the pose interpolated between the previous and the
// current frame (lerp / slerp), so the substeps see a smooth motion instead of one jolt per frame.
// Results: GetDisplacement() for a renderer / deformer, and optional bones driven by the node displacements.
using UnityEngine;

namespace JiggleTissue
{
    public enum TissueSide { Right = 0, Left = 1 }   // = TissueSim side index (side 0 is s = −1 = the character's right)

    [DefaultExecutionOrder(10000)]
    [DisallowMultipleComponent]
    public class JiggleTissueBehaviour : MonoBehaviour
    {
        [Tooltip("胴体の基準フレーム（+x キャラの右, +y 上, +z 前）。未設定ならこの Transform")]
        public Transform torsoFrame;

        [Header("形状")]
        [Tooltip("胸の静止形状（モデルから測った値）。未設定なら CK_Torso_Clothed の値")]
        public TissueShapeAsset shape;

        [Header("組織")]
        [Tooltip("基本振動数（Hz, 体積 731 cm³ のとき。index.html 0.5〜5）。ハイ 3.6 / 標準 2.0 / ソフト 1.5")]
        [Range(0.5f, 5f)] public float frequency = 2.0f;
        [Tooltip("減衰比 ζ（index.html 0.1〜2）。ハイ 0.75 / 標準 0.5 / ソフト 0.25")]
        [Range(0.1f, 2f)] public float damping = 0.5f;
        [Tooltip("上部の波打ちの最大振幅（mm）。0 で波打ちのみ無効")]
        [Range(0f, 18f)] public float rippleMm = 9f;
        [Tooltip("組織内の連結の、連結方向の硬さ（小さいほどよく伸び縮み）")]
        [Range(0.1f, 1f)] public float linkAxial = 0.2f;
        [Tooltip("クーパー靭帯の強さ（0 でなし）")]
        [Range(0f, 3f)] public float ligamentUpper = 2.15f;
        [Range(0f, 3f)] public float ligamentSeptum = 0f;
        [Range(0f, 3f)] public float ligamentFold = 1f;

        [Header("付着点・質点の静止位置のオフセット (m): x 外側, y 上, z 前")]
        public Vector3 upperAttachment;
        public Vector3 septumAttachment;
        public Vector3 foldAttachment;
        public Vector3 baseNodeOffset;
        public Vector3 middleNodeOffset;
        public Vector3 frontNodeOffset;

        [Header("シミュレーション")]
        [Tooltip("サブステップの周波数 (Hz)。2000 = ブラウザ版と同じ。1000 でも誤差はほぼ同等")]
        [Range(240f, 4000f)] public float substepRate = 2000f;
        [Tooltip("1 フレームで進める時間の上限 (s)。ヒッチで大量のサブステップが走るのを防ぐ")]
        public float maxDeltaTime = 0.05f;
        [Tooltip("フレーム間の姿勢をサブステップごとに補間する")]
        public bool interpolatePose = true;
        [Tooltip("1 フレームでこれ以上動いたらワープとみなしてリセット (m)")]
        public float teleportDistance = 1f;

        [Header("出力")]
        [Tooltip("ボーンへ渡す変位の倍率")]
        public float displacementScale = 1f;
        [Tooltip("右側の質点（胸壁側・中間・前面）で動かすボーン。空欄可")]
        public Transform[] rightNodeBones = new Transform[3];
        [Tooltip("左側の質点（胸壁側・中間・前面）で動かすボーン。空欄可")]
        public Transform[] leftNodeBones = new Transform[3];
        public bool drawGizmos = true;

        TissueSim sim;
        FrameStepper stepper;
        readonly Vector3[] bindLocal = new Vector3[6], lastWritten = new Vector3[6];
        readonly bool[] boneInit = new bool[6];

        public TissueSim Simulation { get { EnsureSim(); return sim; } }
        public int LastSubsteps => stepper != null ? stepper.LastSubsteps : 0;

        /// <summary>The torso frame actually used (torsoFrame, or this Transform).</summary>
        public Transform TorsoFrame => torsoFrame ? torsoFrame : transform;
        Transform Frame => TorsoFrame;

        // ---------- Unity (left-handed, x right) ↔ simulation (right-handed, x = character left) ----------
        // mirror S = diag(−1, 1, 1): vectors flip x; a rotation R becomes S·R·S, i.e. quaternion (w, x, −y, −z)
        public static V3 ToSim(Vector3 v) => new V3(-v.x, v.y, v.z);
        public static Vector3 ToUnity(V3 v) => new Vector3((float)-v.x, (float)v.y, (float)v.z);
        public static Qd ToSim(Quaternion q) => new Qd(q.w, q.x, -q.y, -q.z);

        void Awake() { EnsureSim(); }

        void OnEnable() { EnsureSim(); stepper.Reset(); }

        void EnsureSim()
        {
            if (sim == null) sim = new TissueSim();
            if (stepper == null) stepper = new FrameStepper(sim);
        }

        /// <summary>Restart from rest at the current pose (call after teleporting the character).</summary>
        public void ResetSimulation() { EnsureSim(); stepper.Reset(); }

        TissueShapeAsset appliedShape; int appliedRevision; bool shapeApplied;

        /// <summary>Apply the shape asset if it was changed or edited (resets the motion, like the model switch of index.html).</summary>
        void SyncShape()
        {
            int rev = shape ? shape.Revision : 0;
            if (shapeApplied && appliedShape == shape && appliedRevision == rev) return;
            sim.Shape = shape ? shape.ToShape() : TissueShape.Default;
            appliedShape = shape; appliedRevision = rev; shapeApplied = true;
        }

        void SyncParams()
        {
            SyncShape();
            var P = sim.P;
            P.f = frequency; P.zeta = damping; P.linkAx = linkAxial;
            P.ligUp = ligamentUpper; P.ligSep = ligamentSeptum; P.ligImf = ligamentFold;
            var A = sim.Adj; float lim = (float)TissueSim.ANCH_LIM;
            A.up = Clamped(upperAttachment, lim); A.sep = Clamped(septumAttachment, lim); A.imf = Clamped(foldAttachment, lim);
            A.n0 = Clamped(baseNodeOffset, lim); A.n1 = Clamped(middleNodeOffset, lim); A.n2 = Clamped(frontNodeOffset, lim);
        }
        // these are (outward, up, forward), already mirrored per side by the simulation: no axis flip here
        static V3 Clamped(Vector3 v, float lim) => new V3(Mathf.Clamp(v.x, -lim, lim), Mathf.Clamp(v.y, -lim, lim), Mathf.Clamp(v.z, -lim, lim));

        void LateUpdate()
        {
            EnsureSim();
            SyncParams();
            stepper.SubstepRate = substepRate; stepper.MaxDeltaTime = maxDeltaTime;
            stepper.Interpolate = interpolatePose; stepper.TeleportDistance = teleportDistance;
            var fr = Frame;
            stepper.Advance(ToSim(fr.position), ToSim(fr.rotation), Time.deltaTime);
            DriveBones(fr);
        }

        /// <summary>Displacement of a node from the rest geometry, in the torso frame (Unity axes, metres).</summary>
        public Vector3 GetDisplacement(TissueSide side, int node)
        {
            EnsureSim();
            return ToUnity(sim.Displacement((int)side, node));
        }

        /// <summary>Current node position in the torso frame (Unity axes).</summary>
        public Vector3 GetNodeLocal(TissueSide side, int node)
        {
            EnsureSim();
            int s = (int)side;
            return ToUnity(sim.NodeRest(sim.B[s].s, node) + sim.B[s].n[node].u);
        }

        void DriveBones(Transform fr)
        {
            for (int s = 0; s < 2; s++)
            {
                var bones = s == 0 ? rightNodeBones : leftNodeBones;
                if (bones == null) continue;
                for (int i = 0; i < 3 && i < bones.Length; i++)
                {
                    var bone = bones[i];
                    if (!bone) continue;
                    int k = s * 3 + i;
                    if (!boneInit[k]) { bindLocal[k] = bone.localPosition; boneInit[k] = true; }
                    // animated bones get a fresh localPosition every frame; otherwise start from the bind pose
                    Vector3 basePos = bone.localPosition == lastWritten[k] ? bindLocal[k] : bone.localPosition;
                    Vector3 world = fr.TransformDirection(GetDisplacement((TissueSide)s, i)) * displacementScale;
                    Vector3 local = bone.parent ? bone.parent.InverseTransformVector(world) : world;
                    bone.localPosition = basePos + local;
                    lastWritten[k] = bone.localPosition;
                }
            }
        }

        void OnDisable()
        {
            // put driven bones back where they were
            for (int s = 0; s < 2; s++)
            {
                var bones = s == 0 ? rightNodeBones : leftNodeBones;
                if (bones == null) continue;
                for (int i = 0; i < 3 && i < bones.Length; i++)
                    if (bones[i] && boneInit[s * 3 + i]) { bones[i].localPosition = bindLocal[s * 3 + i]; boneInit[s * 3 + i] = false; }
            }
        }

        // ---------- gizmos: rest shape, nodes, ligaments (also in edit mode, to align the frame) ----------
        void OnDrawGizmos()
        {
            if (!drawGizmos) return;
            EnsureSim();
            if (!Application.isPlaying) SyncParams();
            sim.Prepare();
            var fr = Frame;
            Matrix4x4 frameM = Matrix4x4.TRS(fr.position, fr.rotation, Vector3.one);
            bool live = Application.isPlaying && sim.B[0].init;

            for (int si = 0; si < 2; si++)
            {
                var b = sim.B[si];
                // approximate rest shape: an ellipsoid with the mean of the − / + radii, centred between them
                V3 rP = sim.ShapeRP, rN = sim.ShapeRN;
                V3 rad = (rP + rN) * 0.5, off = (rP - rN) * 0.5;
                M3 rot = M3.Identity;                                        // the extents are along the torso axes
                V3 E = sim.ShapeE;
                Gizmos.color = new Color(1f, 0.75f, 0.6f, 0.35f);
                Gizmos.matrix = frameM * ShapeMatrix(b.s, E, rot, off, rad);
                Gizmos.DrawWireSphere(Vector3.zero, 1f);
                Gizmos.matrix = frameM;

                Vector3[] nodes = new Vector3[3];
                for (int i = 0; i < 3; i++)
                {
                    V3 rest = sim.NodeRest(b.s, i);
                    nodes[i] = ToUnity(live ? rest + b.n[i].u : rest);
                    Gizmos.color = Color.white;
                    Gizmos.DrawWireSphere(ToUnity(rest), 0.004f);
                    Gizmos.color = i == 0 ? new Color(1f, 0.48f, 0.27f) : i == 1 ? new Color(1f, 0.69f, 0.13f) : new Color(1f, 0.88f, 0.4f);
                    Gizmos.DrawSphere(nodes[i], 0.004f + 0.009f * (float)TissueSim.NODE_M[i]);
                }
                Gizmos.color = new Color(1f, 0.78f, 0.35f);
                Gizmos.DrawLine(nodes[0], nodes[1]); Gizmos.DrawLine(nodes[1], nodes[2]);
                foreach (var l in b.lig)
                {
                    if (l.kt <= 0) continue;
                    Vector3 a = ToUnity(l.A);
                    float ref0 = (float)(l.Treq > 0 ? l.Treq : 0.15 * TissueSim.NODE_M[l.node] * TissueSim.G);
                    float r = live ? (float)l.T / ref0 : 1f;
                    Gizmos.color = live && l.T <= 1e-6 ? new Color(0.63f, 0.67f, 0.73f) : Color.Lerp(new Color(0.47f, 0.86f, 0.35f), new Color(1f, 0.2f, 0.2f), Mathf.Clamp01(r / 2.5f));
                    Gizmos.DrawLine(a, nodes[l.node]);
                    Gizmos.DrawCube(a, Vector3.one * 0.006f);
                }
            }
            Gizmos.matrix = Matrix4x4.identity;
        }

        // torso-local (Unity axes) matrix of the rest ellipsoid of side s; the simulation mirrors the +x shape for s = −1
        static Matrix4x4 ShapeMatrix(int s, V3 E, M3 rot, V3 off, V3 rad)
        {
            // simulation coords: p = Ms · (E + rot · (off + rad ⊙ unit)), Ms = diag(s, 1, 1); Unity coords: S · p
            double mx = -s;   // combined x sign of S · Ms
            V3 c = E + rot.Mul(off);
            var m = new Matrix4x4();
            m.SetColumn(0, new Vector4((float)(mx * rot.m0 * rad.x), (float)(rot.m3 * rad.x), (float)(rot.m6 * rad.x), 0));
            m.SetColumn(1, new Vector4((float)(mx * rot.m1 * rad.y), (float)(rot.m4 * rad.y), (float)(rot.m7 * rad.y), 0));
            m.SetColumn(2, new Vector4((float)(mx * rot.m2 * rad.z), (float)(rot.m5 * rad.z), (float)(rot.m8 * rad.z), 0));
            m.SetColumn(3, new Vector4((float)(mx * c.x), (float)c.y, (float)c.z, 1));
            return m;
        }
    }
}
