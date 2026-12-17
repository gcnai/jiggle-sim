// Feeds the jiggle-sim deformation to the materials of the given renderers (Built-in render pipeline, shaders
// that call JiggleTissueDeform(), e.g. "JiggleTissue/Standard").
//
// Each LateUpdate, after JiggleTissueBehaviour has stepped the physics:
//   · shape, node displacements and the torso-frame matrices → MaterialPropertyBlock of each renderer
//   · volume correction: on the GPU (compute shader, index.html's exact quadrature, both sides every frame,
//     no CPU cost) or, where compute shaders are unavailable, on the CPU with a cheaper quadrature.
//
// shapeScale maps the simulation's model (the body model the shape was measured on, TissueShapeAsset) onto the
// character: torso-frame metres = simulation metres × shapeScale. Fit it, with the torso frame's position, so the
// rest-shape gizmo of JiggleTissueBehaviour (drawn ×1) lines up with the mesh at shapeScale; see the README.
using UnityEngine;

namespace JiggleTissue
{
    [DefaultExecutionOrder(10010)]
    [DisallowMultipleComponent]
    public class JiggleTissueRenderer : MonoBehaviour
    {
        [Tooltip("物理を回している JiggleTissueBehaviour")]
        public JiggleTissueBehaviour tissue;
        [Tooltip("変形させるレンダラー（マテリアルは JiggleTissueDeform を呼ぶシェーダー）")]
        public Renderer[] renderers;
        [Tooltip("シミュレーションの形状（形状を測ったモデルの寸法）を何倍してキャラクターに合わせるか")]
        public float shapeScale = 1f;

        [Header("体積補正")]
        public bool volumeCorrection = true;
        [Tooltip("JiggleTissueVolume.compute。未設定、または compute shader 非対応なら CPU で計算")]
        public ComputeShader volumeCompute;
        [Tooltip("CPU 計算時の格子の細かさ。形状に求積点がない場合だけ使います")]
        [Range(4, 8)] public int cpuQuadResolution = 6;
        [Tooltip("CPU 計算時の反復回数（ブラウザ版 5）")]
        [Range(1, 5)] public int cpuIterations = 3;
        [Tooltip("CPU 計算時、左右を1フレームおきに更新する（ブラウザ版と同じ。負荷半分）")]
        public bool cpuAlternateSides = false;

        [Header("その他")]
        [Tooltip("揺れで画面外判定されないよう、レンダラーの境界を広げる量 (m)")]
        public float boundsPadding = 0.12f;

        TissueWarp warp, cpuWarp;
        MaterialPropertyBlock mpb;
        RenderTexture volTex;
        ComputeBuffer quadBuf;
        int quadShape = -1;
        int kernel = -1;
        readonly double[] cpuW = { 1, 1 };
        int frameCount;
        readonly Vector4[] va = new Vector4[2], vb = new Vector4[2], vf = new Vector4[2];
        readonly V3[] C = new V3[2], Ad = new V3[2], Bd = new V3[2], Fd = new V3[2], K = new V3[2];

        /// <summary>True when the volume correction runs on the GPU.</summary>
        public bool UsingGpuVolume => volumeCorrection && volumeCompute && SystemInfo.supportsComputeShaders;

        static class ID
        {
            public static readonly int Enabled = Shader.PropertyToID("_JT_Enabled"), WorldToSim = Shader.PropertyToID("_JT_WorldToSim"),
                SimToWorld = Shader.PropertyToID("_JT_SimToWorld"), E = Shader.PropertyToID("_JT_E"), RP = Shader.PropertyToID("_JT_RP"),
                RN = Shader.PropertyToID("_JT_RN"), Rot0 = Shader.PropertyToID("_JT_Rot0"), Rot1 = Shader.PropertyToID("_JT_Rot1"),
                Rot2 = Shader.PropertyToID("_JT_Rot2"), VolTex = Shader.PropertyToID("_JT_VolTex"), VolFromTex = Shader.PropertyToID("_JT_VolFromTex"),
                Quad = Shader.PropertyToID("_JT_Quad"), QuadCount = Shader.PropertyToID("_JT_QuadCount"), VolIterations = Shader.PropertyToID("_JT_VolIterations"),
                Zf = Shader.PropertyToID("_JT_Zf"), VA = Shader.PropertyToID("_JT_VA"), VB = Shader.PropertyToID("_JT_VB"), VF = Shader.PropertyToID("_JT_VF"),
                VolOut = Shader.PropertyToID("_JT_VolOut");
            public static readonly int[] C = { Shader.PropertyToID("_JT_C0"), Shader.PropertyToID("_JT_C1") },
                A = { Shader.PropertyToID("_JT_A0"), Shader.PropertyToID("_JT_A1") },
                B = { Shader.PropertyToID("_JT_B0"), Shader.PropertyToID("_JT_B1") },
                F = { Shader.PropertyToID("_JT_F0"), Shader.PropertyToID("_JT_F1") },
                K = { Shader.PropertyToID("_JT_K0"), Shader.PropertyToID("_JT_K1") };
        }

        void OnEnable()
        {
            if (mpb == null) mpb = new MaterialPropertyBlock();
            if (warp == null) warp = new TissueWarp();
            if (cpuWarp == null) cpuWarp = new TissueWarp();
            PadBounds();
        }

        void OnDisable()
        {
            if (renderers != null && mpb != null)
                foreach (var r in renderers)
                {
                    if (!r) continue;
                    r.GetPropertyBlock(mpb); mpb.SetFloat(ID.Enabled, 0); r.SetPropertyBlock(mpb);
                }
            ReleaseGpu();
        }

        void PadBounds()
        {
            if (renderers == null || boundsPadding <= 0) return;
            foreach (var r in renderers)
            {
                if (!r) continue;
                if (r is SkinnedMeshRenderer smr && smr.updateWhenOffscreen) continue;   // recomputed every frame
                var b = r.localBounds;
                Vector3 sc = r.transform.lossyScale;
                float s = Mathf.Max(Mathf.Abs(sc.x), Mathf.Abs(sc.y), Mathf.Abs(sc.z), 1e-6f);
                b.Expand(2 * boundsPadding / s);
                r.localBounds = b;
            }
        }

        void ReleaseGpu()
        {
            if (quadBuf != null) { quadBuf.Release(); quadBuf = null; }
            if (volTex) { volTex.Release(); Destroy(volTex); volTex = null; }
            quadShape = -1;
        }

        static Vector4 V4(V3 v, double w = 0) => new Vector4((float)v.x, (float)v.y, (float)v.z, (float)w);

        void LateUpdate() { Apply(); }

        /// <summary>Push the current simulation state to the renderers (LateUpdate does this every frame).</summary>
        public void Apply()
        {
            if (mpb == null) OnEnable();
            if (!tissue || tissue.Simulation == null || renderers == null) return;
            var sim = tissue.Simulation;
            warp.UpdateFrom(sim);

            for (int side = 0; side < 2; side++)
            {
                int s = side == 0 ? -1 : 1;
                C[side] = sim.RestLocal(s);
                Ad[side] = sim.Displacement(side, 0); Bd[side] = sim.Displacement(side, 1); Fd[side] = sim.Displacement(side, 2);
                K[side] = warp.StretchAxis(side, Ad[side], Fd[side]);
                double gain = Mathf.Clamp(tissue.rippleMm, 0f, 18f) / 9.0;
                va[side] = V4(Ad[side], sim.B[side].early * gain);
                vb[side] = V4(Bd[side], sim.B[side].late * gain);
                vf[side] = V4(Fd[side]);
            }

            bool gpu = UsingGpuVolume && DispatchVolume();
            if (!gpu)
            {
                if (volumeCorrection)
                {
                    cpuWarp.QuadResolution = cpuQuadResolution; cpuWarp.VolumeIterations = cpuIterations;
                    cpuWarp.UpdateFrom(sim);
                    frameCount++;
                    for (int side = 0; side < 2; side++)
                        if (!cpuAlternateSides || (frameCount & 1) == side)
                            cpuWarp.VolumeCorrection(side, Ad[side], Bd[side], Fd[side], out _, out cpuW[side]);
                }
                else { cpuW[0] = 1; cpuW[1] = 1; }
            }

            Transform fr = tissue.TorsoFrame;
            Matrix4x4 simToWorld = Matrix4x4.TRS(fr.position, fr.rotation, Vector3.one) * Matrix4x4.Scale(new Vector3(-shapeScale, shapeScale, shapeScale));
            Matrix4x4 worldToSim = simToWorld.inverse;
            M3 rot = warp.Rot;

            foreach (var r in renderers)
            {
                if (!r) continue;
                r.GetPropertyBlock(mpb);
                mpb.SetFloat(ID.Enabled, 1);
                mpb.SetMatrix(ID.WorldToSim, worldToSim);
                mpb.SetMatrix(ID.SimToWorld, simToWorld);
                mpb.SetVector(ID.E, V4(warp.E, warp.Zf));
                mpb.SetVector(ID.RP, V4(warp.RP)); mpb.SetVector(ID.RN, V4(warp.RN));
                mpb.SetVector(ID.Rot0, new Vector4((float)rot.m0, (float)rot.m1, (float)rot.m2, 0));
                mpb.SetVector(ID.Rot1, new Vector4((float)rot.m3, (float)rot.m4, (float)rot.m5, 0));
                mpb.SetVector(ID.Rot2, new Vector4((float)rot.m6, (float)rot.m7, (float)rot.m8, 0));
                for (int side = 0; side < 2; side++)
                {
                    mpb.SetVector(ID.C[side], V4(C[side])); mpb.SetVector(ID.A[side], va[side]);
                    mpb.SetVector(ID.B[side], vb[side]); mpb.SetVector(ID.F[side], V4(Fd[side]));
                    mpb.SetVector(ID.K[side], V4(K[side], cpuW[side]));
                }
                mpb.SetFloat(ID.VolFromTex, gpu ? 1 : 0);
                if (gpu) mpb.SetTexture(ID.VolTex, volTex);
                r.SetPropertyBlock(mpb);
            }
        }

        bool DispatchVolume()
        {
            if (kernel < 0) kernel = volumeCompute.FindKernel("Volume");
            if (quadBuf == null || quadShape != tissue.Simulation.ShapeVersion)
            {
                ReleaseGpu();
                int n = warp.QuadCount;                // the shape's quadrature (index.html MODEL.vol), else the 8³ grid
                if (n > 512) return false;
                var data = new Vector4[2 * n];
                for (int side = 0; side < 2; side++)
                    for (int i = 0; i < n; i++) { warp.GetQuad(side, i, out V3 R, out double w); data[side * n + i] = V4(R, w); }
                quadBuf = new ComputeBuffer(2 * n, 16);
                quadBuf.SetData(data);
                volTex = new RenderTexture(2, 1, 0, RenderTextureFormat.RFloat, RenderTextureReadWrite.Linear)
                { enableRandomWrite = true, filterMode = FilterMode.Point, wrapMode = TextureWrapMode.Clamp, name = "JiggleTissueVolume" };
                volTex.Create();
                quadShape = tissue.Simulation.ShapeVersion;
            }
            var cs = volumeCompute;
            cs.SetBuffer(kernel, ID.Quad, quadBuf);
            cs.SetInt(ID.QuadCount, quadBuf.count / 2);
            cs.SetInt(ID.VolIterations, warp.VolumeIterations);
            cs.SetFloat(ID.Zf, (float)warp.Zf);
            cs.SetVectorArray(ID.VA, va); cs.SetVectorArray(ID.VB, vb); cs.SetVectorArray(ID.VF, vf);
            cs.SetTexture(kernel, ID.VolOut, volTex);
            cs.Dispatch(kernel, 2, 1, 1);
            return true;
        }

        /// <summary>The GPU volume result (2×1, cross-section scale per side), or null on the CPU path.</summary>
        public Texture VolumeTexture => volTex;
        public double CpuVolumeScale(int side) => cpuW[side];

        /// <summary>For tests: the CPU-side TissueWarp holding the current shape.</summary>
        public TissueWarp Warp => warp;
    }
}
