// Rest shape of the breast of one body model (TissueShape) as an asset, for JiggleTissueBehaviour.shape.
//
// The values are measured from the body mesh by tools/build_mesh.py and are the same as index.html's
// MODELS[i].shape and MODELS[i].vol (the demo's importer copies them). All in the simulation's torso frame,
// +x side, x = outward, y = up, z = forward, metres of the simulation model.
using System;
using UnityEngine;

namespace JiggleTissue
{
    [CreateAssetMenu(menuName = "JiggleTissue/Tissue Shape", fileName = "TissueShape")]
    public class TissueShapeAsset : ScriptableObject
    {
        [Tooltip("胸（胸壁より前の部分）の重心")]
        public Vector3 centroid = new Vector3(0.1161f, 0.0017f, 0.1332f);
        [Tooltip("重心から + 側（外側・上・前）への広がり")]
        public Vector3 extentPositive = new Vector3(0.1239f, 0.1503f, 0.1048f);
        [Tooltip("重心から − 側（内側・下・後ろ）への広がり")]
        public Vector3 extentNegative = new Vector3(0.1161f, 0.1217f, 0.1832f);
        [Tooltip("重心を通る前後の線上での胸壁の z")]
        public float chestWallZ = 0.0898f;
        [Tooltip("重心を通る前後の線上での胸の前面の z")]
        public float frontZ = 0.2332f;
        [Tooltip("片側の胸の体積 (cm³)。大きさ（質量と振動数）を決めます")]
        public float volume = 6160f;
        [Tooltip("体積補正の求積点（x, y, z (m), 重み (m³)）。最大 512 点。空なら広がりの楕円体を使います")]
        [HideInInspector] public Vector4[] quadrature = Array.Empty<Vector4>();

        [NonSerialized] int revision;
        /// <summary>Changes whenever the asset is edited (JiggleTissueBehaviour re-applies it).</summary>
        public int Revision => revision;

        void OnValidate() { revision++; }

        public TissueShape ToShape()
        {
            var sh = new TissueShape
            {
                E = new V3(centroid.x, centroid.y, centroid.z),
                rP = new V3(extentPositive.x, extentPositive.y, extentPositive.z),
                rN = new V3(extentNegative.x, extentNegative.y, extentNegative.z),
                wallZ = chestWallZ, frontZ = frontZ, vol = volume
            };
            if (quadrature != null && quadrature.Length > 0)
            {
                sh.quad = new double[quadrature.Length * 4];
                for (int i = 0; i < quadrature.Length; i++)
                {
                    sh.quad[4 * i] = quadrature[i].x; sh.quad[4 * i + 1] = quadrature[i].y; sh.quad[4 * i + 2] = quadrature[i].z;
                    sh.quad[4 * i + 3] = quadrature[i].w;
                }
            }
            return sh;
        }
    }
}
