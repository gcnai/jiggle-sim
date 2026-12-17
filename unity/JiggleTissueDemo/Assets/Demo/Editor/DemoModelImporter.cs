// Demo: imports the body models embedded in index.html (MODELS, written by tools/build_mesh.py) as Unity assets.
//   Assets/Demo/Generated/<id>.asset        the mesh: positions and normals in Unity axes (x = the character's right),
//                                           TEXCOORD2 / TEXCOORD3 = (surface gradient of the side 0 / side 1 mask, mask),
//                                           colour = (breast core, cut face, ambient occlusion, 1)
//   Assets/Demo/Generated/<id>.shape.asset  the rest shape and volume quadrature (TissueShapeAsset)
// The decoding follows index.html's decodeMesh(): normals and mask gradients are area-weighted averages over the
// triangles. Menu: JiggleTissue/Import Models from index.html (the scene builder runs it too).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text.RegularExpressions;
using JiggleTissue;
using UnityEditor;
using UnityEngine;

public static class DemoModelImporter
{
    public const string OutDir = "Assets/Demo/Generated";

    public sealed class Imported
    {
        public string id, label, name;
        public Mesh mesh;
        public TissueShapeAsset shape;
        public Vector3 capN;
    }

    [Serializable] class Meta { public int nV, nT; public double[] lo, sc, capN; }
    [Serializable] class ShapeJson { public double[] E, rP, rN; public double wallZ, frontZ, vol; }
    [Serializable] class VolJson { public int[] v; }

    /// <summary>index.html of the repository (two folders above the Unity project).</summary>
    public static string HtmlPath => Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..", "..", "index.html"));

    [MenuItem("JiggleTissue/Import Models from index.html")]
    public static void ImportMenu() { Import(); }

    public static List<Imported> Import()
    {
        string path = HtmlPath;
        if (!File.Exists(path)) throw new FileNotFoundException("index.html not found (the demo imports its models from it)", path);
        string html = File.ReadAllText(path);
        var re = new Regex(@"MODELS\.push\(\{ id: (""[^""]*""), label: (""[^""]*""), name: (""[^""]*""), meta: (\{[^}]*\}),\s*shape: (\{[^}]*\}),\s*vol: (\[[^\]]*\]),\s*b64: '([A-Za-z0-9+/=]*)' \}\);");
        var list = new List<Imported>();
        if (!AssetDatabase.IsValidFolder(OutDir)) AssetDatabase.CreateFolder("Assets/Demo", "Generated");
        foreach (Match m in re.Matches(html))
        {
            var r = new Imported { id = JsonString(m.Groups[1].Value), label = JsonString(m.Groups[2].Value), name = JsonString(m.Groups[3].Value) };
            var meta = JsonUtility.FromJson<Meta>(m.Groups[4].Value);
            var sh = JsonUtility.FromJson<ShapeJson>(m.Groups[5].Value);
            var vol = JsonUtility.FromJson<VolJson>("{\"v\":" + m.Groups[6].Value + "}").v;
            r.mesh = Decode(meta, Convert.FromBase64String(m.Groups[7].Value), r.id);
            r.capN = new Vector3((float)meta.capN[0], (float)meta.capN[1], (float)meta.capN[2]);

            string meshPath = $"{OutDir}/{r.id}.asset", shapePath = $"{OutDir}/{r.id}.shape.asset";
            var oldMesh = AssetDatabase.LoadAssetAtPath<Mesh>(meshPath);
            if (oldMesh) { EditorUtility.CopySerialized(r.mesh, oldMesh); r.mesh = oldMesh; }
            else AssetDatabase.CreateAsset(r.mesh, meshPath);

            var shape = AssetDatabase.LoadAssetAtPath<TissueShapeAsset>(shapePath);
            bool create = !shape;
            if (create) shape = ScriptableObject.CreateInstance<TissueShapeAsset>();
            shape.name = r.id;
            shape.centroid = V(sh.E); shape.extentPositive = V(sh.rP); shape.extentNegative = V(sh.rN);
            shape.chestWallZ = (float)sh.wallZ; shape.frontZ = (float)sh.frontZ; shape.volume = (float)sh.vol;
            // index.html: x, y, z in 0.1 mm, weight in mm³ → m, m³
            var q = new Vector4[vol.Length / 4];
            for (int i = 0; i < q.Length; i++) q[i] = new Vector4(vol[4 * i] * 1e-4f, vol[4 * i + 1] * 1e-4f, vol[4 * i + 2] * 1e-4f, vol[4 * i + 3] * 1e-9f);
            shape.quadrature = q;
            if (create) AssetDatabase.CreateAsset(shape, shapePath); else EditorUtility.SetDirty(shape);
            r.shape = shape;
            list.Add(r);
            Debug.Log($"[JiggleTissue demo] model {r.id} ({r.label}): {meta.nV} vertices, {meta.nT} triangles, {q.Length} quadrature points");
        }
        if (list.Count == 0) throw new Exception("no MODELS.push blocks found in " + path);
        AssetDatabase.SaveAssets();
        return list;
    }

    static Vector3 V(double[] a) => new Vector3((float)a[0], (float)a[1], (float)a[2]);
    static string JsonString(string quoted) => JsonUtility.FromJson<StrJson>("{\"s\":" + quoted + "}").s;
    [Serializable] class StrJson { public string s; }

    /// <summary>index.html decodeMesh() → Unity mesh (simulation x mirrored to Unity's x).</summary>
    static Mesh Decode(Meta meta, byte[] bin, string name)
    {
        int nV = meta.nV, nT = meta.nT;
        var pos = new double[3 * nV];
        for (int i = 0; i < 3 * nV; i++) pos[i] = meta.lo[i % 3] + BitConverter.ToUInt16(bin, 2 * i) * meta.sc[i % 3];
        int maskAt = 6 * nV, aoAt = 10 * nV, idxAt = 11 * nV + (11 * nV) % 2;
        double Mask(int v, int ch) => bin[maskAt + 4 * v + ch] / 255.0;
        var idx = new int[3 * nT];
        for (int i = 0; i < 3 * nT; i++) idx[i] = BitConverter.ToUInt16(bin, idxAt + 2 * i);

        var nrm = new double[3 * nV]; var g0 = new double[3 * nV]; var g1 = new double[3 * nV]; var wsum = new double[nV];
        for (int t = 0; t < nT; t++)
        {
            int a = idx[3 * t], b = idx[3 * t + 1], c = idx[3 * t + 2];
            double[] e1 = { pos[3 * b] - pos[3 * a], pos[3 * b + 1] - pos[3 * a + 1], pos[3 * b + 2] - pos[3 * a + 2] };
            double[] e2 = { pos[3 * c] - pos[3 * a], pos[3 * c + 1] - pos[3 * a + 1], pos[3 * c + 2] - pos[3 * a + 2] };
            double[] N = Cross(e1, e2);
            double A2 = N[0] * N[0] + N[1] * N[1] + N[2] * N[2];
            if (A2 < 1e-20) continue;
            double area = Math.Sqrt(A2) / 2;
            double[] k2 = Cross(e2, N), k1 = Cross(N, e1);
            // gradient of the linear interpolant on the triangle: ((f_b − f_a)(e2 × N) + (f_c − f_a)(N × e1)) / |N|²
            double[] Grad(int ch)
            {
                double fa = Mask(a, ch), fb = Mask(b, ch) - fa, fc = Mask(c, ch) - fa;
                return new[] { (fb * k2[0] + fc * k1[0]) / A2, (fb * k2[1] + fc * k1[1]) / A2, (fb * k2[2] + fc * k1[2]) / A2 };
            }
            double[] ga = Grad(0), gb = Grad(1);
            foreach (int v in new[] { a, b, c })
            {
                for (int k = 0; k < 3; k++) { nrm[3 * v + k] += N[k]; g0[3 * v + k] += ga[k] * area; g1[3 * v + k] += gb[k] * area; }
                wsum[v] += area;
            }
        }

        // simulation (x = character's left) → Unity (x = character's right): mirror x. Positions, normals and the
        // mask gradients (covectors) all flip x. The mirror turns each triangle's winding around (cross(e1, e2)
        // would point inwards), so two corners of every triangle swap to keep the front faces outside.
        var vtx = new Vector3[nV]; var nn = new Vector3[nV]; var u2 = new Vector4[nV]; var u3 = new Vector4[nV]; var col = new Color32[nV];
        for (int v = 0; v < nV; v++)
        {
            double l = Math.Sqrt(nrm[3 * v] * nrm[3 * v] + nrm[3 * v + 1] * nrm[3 * v + 1] + nrm[3 * v + 2] * nrm[3 * v + 2]);
            if (l == 0) l = 1;
            double w = wsum[v] > 0 ? wsum[v] : 1;
            vtx[v] = new Vector3((float)-pos[3 * v], (float)pos[3 * v + 1], (float)pos[3 * v + 2]);
            nn[v] = new Vector3((float)(-nrm[3 * v] / l), (float)(nrm[3 * v + 1] / l), (float)(nrm[3 * v + 2] / l));
            u2[v] = new Vector4((float)(-g0[3 * v] / w), (float)(g0[3 * v + 1] / w), (float)(g0[3 * v + 2] / w), (float)Mask(v, 0));
            u3[v] = new Vector4((float)(-g1[3 * v] / w), (float)(g1[3 * v + 1] / w), (float)(g1[3 * v + 2] / w), (float)Mask(v, 1));
            col[v] = new Color32(bin[maskAt + 4 * v + 2], bin[maskAt + 4 * v + 3], bin[aoAt + v], 255);
        }
        var mesh = new Mesh { name = name, indexFormat = nV > 65535 ? UnityEngine.Rendering.IndexFormat.UInt32 : UnityEngine.Rendering.IndexFormat.UInt16 };
        mesh.vertices = vtx; mesh.normals = nn; mesh.colors32 = col;
        mesh.SetUVs(2, u2); mesh.SetUVs(3, u3);
        for (int t = 0; t < nT; t++) { int tmp = idx[3 * t + 1]; idx[3 * t + 1] = idx[3 * t + 2]; idx[3 * t + 2] = tmp; }
        mesh.triangles = idx;
        mesh.RecalculateBounds();
        return mesh;
    }

    static double[] Cross(double[] a, double[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
}
