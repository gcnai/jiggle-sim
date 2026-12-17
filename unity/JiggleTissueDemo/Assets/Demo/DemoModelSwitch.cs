// Demo: the body models of index.html (its "Model" buttons). Each entry is a mesh and the rest shape measured from
// it, both imported from index.html by the editor (JiggleTissue/Import Models from index.html). Switching sets the
// body mesh and the simulation's shape (which restarts the motion, as in index.html); the choice is remembered.
using System;
using JiggleTissue;
using UnityEngine;

[DefaultExecutionOrder(-100)]
public class DemoModelSwitch : MonoBehaviour
{
    [Serializable]
    public class Entry
    {
        public string id, label;
        public Mesh mesh;
        public TissueShapeAsset shape;
        [Tooltip("腕の切り口の面の法線（+x 側、シミュレーション座標）")]
        public Vector3 capNormal = Vector3.right;
    }

    public Entry[] models = Array.Empty<Entry>();
    public JiggleTissueBehaviour tissue;
    public MeshFilter body;

    const string PrefKey = "jiggle-sim.model";
    public int Current { get; private set; } = -1;

    void Start()
    {
        string id = PlayerPrefs.GetString(PrefKey, "");
        int i = Array.FindIndex(models, m => m.id == id);
        Select(i >= 0 ? i : 0);
    }

    public void Select(int i)
    {
        if (models == null || i < 0 || i >= models.Length) return;
        var m = models[i];
        if (body) body.sharedMesh = m.mesh;
        if (tissue) tissue.shape = m.shape;
        Shader.SetGlobalVector("_DemoCapN", m.capNormal);
        if (Current >= 0 && Current != i) PlayerPrefs.SetString(PrefKey, m.id);
        Current = i;
    }
}
