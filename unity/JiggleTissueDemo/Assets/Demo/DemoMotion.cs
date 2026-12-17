// Demo: moves the character (this Transform = the torso frame's parent) with the motions of index.html
// (idle, walk, run, continuous jump, side steps, fore-aft steps, bow; single jump, shake, hand drag).
// A port of index.html's step() kinematics; the tissue itself is simulated by JiggleTissueBehaviour from the
// resulting pose, like any animated character.
using JiggleTissue;
using UnityEngine;

public class DemoMotion : MonoBehaviour
{
    public enum Mode { Idle, Walk, Run, Jump, Sway, Surge, Bow }

    public Mode mode = Mode.Idle;
    [Tooltip("テンポ（index.html 0.6〜1.6）")]
    [Range(0.6f, 1.6f)] public float tempo = 1f;
    [Tooltip("お辞儀の角度（度）。負で上向きに反る")]
    [Range(-90f, 90f)] public float bowAngle = 60f;

    const double DT = 1.0 / 2000.0;
    Vector3 basePos; Quaternion baseRot; bool hasBase;
    double t, phase, swayPh, surgePh, bowPh, acc;
    double aWalk, aRun, aSway, aSurge, aBow;
    double jumpY, jumpV, jumpTimer, jumpPush;
    readonly double[] dragP = new double[3], dragV = new double[3], dragTgt = new double[3];
    double prevY, prevVy, torsoAcc;
    V3 simP; M3 simR = M3.Identity;

    /// <summary>Hand drag (index.html: Shift / right drag): while active, the body follows the target (simulation axes, m).</summary>
    public bool DragActive { get; set; }
    public V3 DragPosition => new V3(dragP[0], dragP[1], dragP[2]);
    public void SetDragTarget(V3 p)
    {
        dragTgt[0] = Clamp(p.x, 0.45); dragTgt[1] = Clamp(p.y, 0.3); dragTgt[2] = Clamp(p.z, 0.45);
    }
    static double Clamp(double v, double l) => System.Math.Max(-l, System.Math.Min(l, v));

    /// <summary>Vertical acceleration of the torso, smoothed over ~8 ms (m/s², as index.html's torso.acc).</summary>
    public double TorsoAcceleration => torsoAcc;

    void Awake() { if (!hasBase) { basePos = transform.position; baseRot = transform.rotation; hasBase = true; } }

    void Update()
    {
        acc += Mathf.Min(Time.deltaTime, 0.05f);
        while (acc >= DT) { Step(DT); acc -= DT; }
        Apply();
    }

    /// <summary>Advance the motion by dt and pose the Transform (also used by the editor snapshot).</summary>
    public void Tick(double dt)
    {
        Awake();
        for (double s = 0; s < dt - 1e-9; s += DT) Step(DT);
        Apply();
    }

    public void SetMode(Mode m) { mode = m; jumpTimer = 0; }

    /// <summary>One jump (index.html: Space).</summary>
    public void JumpOnce() { if (!(jumpPush > 0) && jumpY < 0.002 && jumpY > -0.02 && System.Math.Abs(jumpV) < 0.4) jumpPush = 0.15; }

    public void Shake()
    {
        dragV[0] += (Random.value < 0.5f ? -1 : 1) * (1.2 + Random.value);
        dragV[1] += 1.2;
        dragV[2] += (Random.value - 0.5) * 1.5;
    }

    static double Approach(double a, double target, double dt) => a + (target - a) * System.Math.Min(1, dt * 2.5);
    static double SStep(double a, double b, double x) { double u = System.Math.Min(1, System.Math.Max(0, (x - a) / (b - a))); return u * u * (3 - 2 * u); }

    void Step(double dt)
    {
        t += dt;
        aWalk = Approach(aWalk, mode == Mode.Walk ? 1 : 0, dt); aRun = Approach(aRun, mode == Mode.Run ? 1 : 0, dt);
        aSway = Approach(aSway, mode == Mode.Sway ? 1 : 0, dt); aSurge = Approach(aSurge, mode == Mode.Surge ? 1 : 0, dt);
        aBow = Approach(aBow, mode == Mode.Bow ? 1 : 0, dt);
        double ws = aWalk + aRun;
        double stepFreq = (ws > 1e-3 ? (aWalk * 1.9 + aRun * 2.8) / ws : 2) * tempo;
        phase += 2 * System.Math.PI * stepFreq * dt;
        swayPh += 2 * System.Math.PI * 1.1 * tempo * dt;
        surgePh += 2 * System.Math.PI * 0.9 * tempo * dt;
        if (mode == Mode.Bow || bowPh % (2 * System.Math.PI) > 0.05) bowPh += 2 * System.Math.PI * 0.22 * tempo * dt;

        // jump: takeoff push, ballistic flight, knee spring on landing
        double ja;
        if (jumpPush > 0) { ja = 12; jumpPush -= dt; }
        else ja = jumpY > 0 ? -9.81 : (-380 * jumpY - 32 * jumpV);
        jumpV += ja * dt; jumpY += jumpV * dt;
        if (mode == Mode.Jump)
        {
            jumpTimer -= dt;
            if (jumpTimer <= 0 && jumpY < 0.001 && jumpY > -0.006 && System.Math.Abs(jumpV) < 0.15) { JumpOnce(); jumpTimer = 0.9 / tempo; }
        }

        // hand drag: stiff spring while held, soft return when released
        double fw = DragActive ? 7 : 2.2, z = DragActive ? 0.9 : 0.45, w = 2 * System.Math.PI * fw;
        for (int i = 0; i < 3; i++)
        {
            double tgt = DragActive ? dragTgt[i] : 0;
            dragV[i] += (w * w * (tgt - dragP[i]) - 2 * z * w * dragV[i]) * dt;
            dragP[i] += dragV[i] * dt;
        }

        double s2 = System.Math.Sin(phase / 2), cp = System.Math.Cos(phase), ss = System.Math.Sin(swayPh);
        double x = aWalk * 0.014 * s2 + aRun * 0.016 * s2 + aSway * 0.10 * ss;
        double y = aWalk * 0.012 * cp + aRun * 0.065 * (System.Math.Sqrt(s2 * s2 + 0.012) - 0.71) + aSway * (0.02 * System.Math.Abs(System.Math.Cos(swayPh)) - 0.013)
                 + 0.0025 * System.Math.Sin(2 * System.Math.PI * 0.25 * t);
        double zz = aWalk * 0.005 * cp + aRun * 0.012 * cp;
        double yaw = aWalk * 0.06 * s2 + aRun * 0.13 * s2 + aSway * 0.05 * ss;
        double pitch = aRun * 0.1 + aWalk * 0.02 + System.Math.Max(-0.25, System.Math.Min(0.25, -dragV[2] * 0.08));
        double roll = aWalk * 0.02 * s2 + aRun * 0.03 * s2 + aSway * 0.06 * ss + System.Math.Max(-0.25, System.Math.Min(0.25, dragV[0] * 0.08));

        double su = System.Math.Sin(surgePh);
        double zSurge = aSurge * 0.12 * su, ySurge = aSurge * (0.015 * System.Math.Abs(System.Math.Cos(surgePh)) - 0.0095), pSurge = aSurge * 0.05 * su;
        double bowProf = SStep(0, 1, System.Math.Min(1, 1.7 * (0.5 - 0.5 * System.Math.Cos(bowPh))));
        double bowAng = aBow * (bowAngle * System.Math.PI / 180) * bowProf;
        const double HIP = 0.6;
        double zBow = HIP * System.Math.Sin(bowAng), yBow = -HIP * (1 - System.Math.Cos(bowAng));

        simP = new V3(dragP[0] + x, dragP[1] + jumpY + y + ySurge + yBow, dragP[2] + zz + zSurge + zBow);
        simR = M3.Rot(yaw, pitch + pSurge + bowAng, roll);

        double vy = (simP.y - prevY) / dt;
        torsoAcc += (System.Math.Abs((vy - prevVy) / dt) - torsoAcc) * System.Math.Min(1, dt / 0.008);
        prevVy = vy; prevY = simP.y;
    }

    // simulation (x = character's left, right-handed) → Unity (x right): mirror x; quaternion (w, x, −y, −z)
    void Apply()
    {
        Qd q = Qd.FromM3(simR);
        transform.SetPositionAndRotation(basePos + baseRot * JiggleTissueBehaviour.ToUnity(simP),
                                         baseRot * new Quaternion((float)q.x, (float)-q.y, (float)-q.z, (float)q.w));
    }

    /// <summary>World position of a point given in this demo's simulation axes relative to the base pose.</summary>
    public Vector3 BaseRotation(Vector3 v) => baseRot * v;
    public Quaternion BaseRot => baseRot;
}
