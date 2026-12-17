using UnityEngine;
#if UNITY_EDITOR
using UnityEditor;
#endif

/// <summary>
/// How to use:
/// - Create empty GameObject, name it something like "RandomRocks" (doesn't really matter)
/// - Drag this script into this object or just "Add Component" if it doesn't crashes (it does for me on old unity version)
/// - Move it wherever you want it to spawn rocks ABOVE terrain (it shoots rays downwards to spawn stuff on ground)
/// - Add assets (rocks) into the script. Go into something like "All Models" on the explorer (usually at the bottom)
///   and there should be 3 rock assets. Click the "+" on the script (under Rock Prefabs) and there should appear a blank
///   Element 0 - drag first asset onto that box. Do it 3 times for all 3 assets.
/// - Tweak some values and see how it works and looks. You can change random seed for different scatter.
/// 
/// All collisions etc. should be baked into the scene so should give relatively good performance (makeStatic option). 
/// If your CPU begins to cry: Change mesh colliders into convex colliders (simpler collider boxes).
/// If that doesn't help then just buy a new PC, no big deal. Anyway it should be performant enough not to lag.
/// 
/// Should also work with newest unity version.
/// </summary>
[DisallowMultipleComponent]
public class BoulderScatter : MonoBehaviour
{
    [Header("What to spawn")]
    [Tooltip("Rock prefabs. Put here some rock assets or something and for each spawn it will pick random one.")]
    public GameObject[] rockPrefabs;

    [Header("Random")]
    public int seed = 12345;

    [Header("Spread")]
    [Range(0, 500)] public int amount = 60;
    [Tooltip("Radius of random spawning. Go into the scene editor to see outline.")]
    [Range(1f, 200f)] public float radius = 40f;

    [Header("Size")]
    [Tooltip("Average size in world units (1 = the prefab's native size).")]
    [Range(0.1f, 20f)] public float size = 2f;
    [Tooltip("0 = all rocks the same size, 1 = sizes range from 0x to 2x the average.")]
    [Range(0f, 1f)] public float sizeVariation = 0.4f;

    [Header("Ground")]
    [Tooltip("Which layers count as ground. Exclude the layer your rocks/player are on.")]
    public LayerMask groundMask = ~0;
    [Tooltip("How far above/below this object to look for ground.")]
    [Range(1f, 500f)] public float rayRange = 100f;
    [Tooltip("How deep rocks sink into the ground, as a fraction of their size.")]
    [Range(0f, 0.5f)] public float sinkAmount = 0.2f;
    public bool alignToSurface = false;
    [Tooltip("If no ground is found under a rock: skip it (on) or place it at this object's height (off).")]
    public bool skipIfNoGround = true;

    [Header("Collision")]
    [Tooltip("Ensure every spawned rock has a MeshCollider (if it doesn't already have a collider).")]
    public bool addMeshColliders = true;
    [Tooltip("Faster on CPU than MeshColliders, but the rocks are already pretty simple and Mesh Colliders are more accurate")]
    public bool convexColliders = false;

    [Header("Workflow")]
    [Tooltip("Regenerate live while you drag sliders (edit mode only). Turn off for very high amounts.")]
    public bool autoRegenerate = true;
    [Tooltip("This thing will be baked or something into the map instead of recalculated during runtime. Better performance.")]
    public bool makeStatic = true;

    [SerializeField, HideInInspector] int builtHash;

    const string ContainerName = "_Boulders";

    // This stuff is generated through claude. Basically it raycasts downwards to spawn stuff
    // on the terrain instead of just letting them fall. Since it already did that and it worked
    // i didn't change it. It should be also a lot more performance friendly instead of just slapping
    // Rigidbody (physics) and letting it fall, since with current code it's "baked" into the scene or something.
    // It adds mesh colliders inside EnsureMeshColliders()
    public void Generate()
    {
        Clear();
        Physics.SyncTransforms(); // make sure colliders are where the editor thinks they are

        var container = new GameObject(ContainerName);
        container.transform.SetParent(transform, false);
        container.SetActive(false); // inactive while filling => our own new rocks can't be hit by the ground raycasts

        // Use a private random sequence without disturbing the game's global Random state.
        var oldState = Random.state;
        Random.InitState(seed);

        Vector3 center = transform.position;
        int prefabCount = rockPrefabs != null ? rockPrefabs.Length : 0;

        for (int i = 0; i < amount; i++)
        {
            Vector2 disc = Random.insideUnitCircle * radius; // uniform over the disc
            float sizeRoll = Random.value * 2f - 1f;
            float yaw = Random.value * 360f;
            int prefabIndex = Random.Range(0, Mathf.Max(1, prefabCount));
            Vector3 squash = new Vector3(Random.Range(0.8f, 1.2f), Random.Range(0.6f, 1f), Random.Range(0.8f, 1.2f));

            float s = size * (1f + sizeRoll * sizeVariation);
            Vector3 origin = new Vector3(center.x + disc.x, center.y + rayRange, center.z + disc.y);

            Vector3 pos;
            Quaternion rot = Quaternion.Euler(0f, yaw, 0f);

            if (Physics.Raycast(origin, Vector3.down, out RaycastHit hit, rayRange * 2f,
                                groundMask, QueryTriggerInteraction.Ignore))
            {
                pos = hit.point + Vector3.down * (s * sinkAmount);
                if (alignToSurface)
                    rot = Quaternion.FromToRotation(Vector3.up, hit.normal) * rot;
            }
            else if (skipIfNoGround)
            {
                continue;
            }
            else
            {
                pos = new Vector3(origin.x, center.y, origin.z);
            }

            GameObject prefab = prefabCount > 0 ? rockPrefabs[prefabIndex] : null;
            GameObject go = Spawn(prefab, container.transform);
            go.name = "Boulder_" + i;
            go.transform.SetPositionAndRotation(pos, rot);
            go.transform.localScale = Vector3.Scale(go.transform.localScale, squash * s);

            if (addMeshColliders)
                EnsureMeshColliders(go, convexColliders);

            if (makeStatic && !Application.isPlaying)
                go.isStatic = true;
        }

        Random.state = oldState;
        container.SetActive(true);

        builtHash = SettingsHash();
#if UNITY_EDITOR
        if (!Application.isPlaying)
        {
            EditorUtility.SetDirty(this);
            UnityEditor.SceneManagement.EditorSceneManager.MarkSceneDirty(gameObject.scene);
        }
#endif
    }

    static void EnsureMeshColliders(GameObject root, bool convex)
    {
        // Search root and children in case the prefab has child mesh objects
        var meshFilters = root.GetComponentsInChildren<MeshFilter>(true);
        foreach (var mf in meshFilters)
        {
            if (mf.sharedMesh == null) continue;

            // Skip if this object already has any collider (e.g., SphereCollider on placeholder or pre-configured prefab)
            if (mf.GetComponent<Collider>() != null) continue;

            var mc = mf.gameObject.AddComponent<MeshCollider>();
            mc.sharedMesh = mf.sharedMesh;
            mc.convex = convex;
        }
    }

    public void Clear()
    {
        Transform c;
        while ((c = transform.Find(ContainerName)) != null)
        {
            if (Application.isPlaying)
            {
                c.gameObject.SetActive(false);
                c.name = ContainerName + "_old";
                Destroy(c.gameObject);
            }
            else
            {
                DestroyImmediate(c.gameObject);
            }
        }
    }

    static GameObject Spawn(GameObject prefab, Transform parent)
    {
        if (prefab == null)
        {
            var sphere = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            sphere.transform.SetParent(parent, false);
            return sphere;
        }
#if UNITY_EDITOR
        if (!Application.isPlaying)
            return (GameObject)PrefabUtility.InstantiatePrefab(prefab, parent);
#endif
        return Instantiate(prefab, parent);
    }

    // ------------------------------------------------------------------ editor niceties

    int SettingsHash()
    {
        unchecked
        {
            int h = 17;
            h = h * 31 + seed;
            h = h * 31 + amount;
            h = h * 31 + radius.GetHashCode();
            h = h * 31 + size.GetHashCode();
            h = h * 31 + sizeVariation.GetHashCode();
            h = h * 31 + groundMask.value;
            h = h * 31 + rayRange.GetHashCode();
            h = h * 31 + sinkAmount.GetHashCode();
            h = h * 31 + (alignToSurface ? 1 : 0);
            h = h * 31 + (skipIfNoGround ? 1 : 0);
            h = h * 31 + (addMeshColliders ? 1 : 0);
            h = h * 31 + (convexColliders ? 1 : 0);
            h = h * 31 + (makeStatic ? 1 : 0);
            if (rockPrefabs != null)
                foreach (var p in rockPrefabs)
                    h = h * 31 + (p != null ? p.name.GetHashCode() : 0);
            return h;
        }
    }

    bool IsUpToDate => builtHash == SettingsHash() && transform.Find(ContainerName) != null;

#if UNITY_EDITOR
    void OnValidate()
    {
        if (!autoRegenerate || Application.isPlaying) return;
        if (IsUpToDate) return;

        EditorApplication.delayCall -= DelayedRegenerate;
        EditorApplication.delayCall += DelayedRegenerate;
    }

    void DelayedRegenerate()
    {
        if (this == null) return;
        if (!gameObject.scene.IsValid()) return;
        Generate();
    }
#endif

    void OnDrawGizmosSelected()
    {
        Gizmos.color = new Color(1f, 0.6f, 0.1f, 0.9f);
        Vector3 c = transform.position;
        Vector3 prev = c + new Vector3(radius, 0f, 0f);
        for (int i = 1; i <= 64; i++)
        {
            float a = i / 64f * Mathf.PI * 2f;
            Vector3 next = c + new Vector3(Mathf.Cos(a) * radius, 0f, Mathf.Sin(a) * radius);
            Gizmos.DrawLine(prev, next);
            prev = next;
        }
    }
}

#if UNITY_EDITOR
[CustomEditor(typeof(BoulderScatter))]
public class BoulderScatterEditor : Editor
{
    public override void OnInspectorGUI()
    {
        DrawDefaultInspector();

        var t = (BoulderScatter)target;
        EditorGUILayout.Space();
        using (new EditorGUILayout.HorizontalScope())
        {
            if (GUILayout.Button("Generate")) t.Generate();

            if (GUILayout.Button("New seed + Generate"))
            {
                Undo.RecordObject(t, "Randomize seed");
                t.seed = Random.Range(0, 1000000);
                t.Generate();
            }

            if (GUILayout.Button("Clear")) t.Clear();
        }
    }
}
#endif