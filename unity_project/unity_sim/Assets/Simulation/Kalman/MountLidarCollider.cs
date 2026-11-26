using UnityEngine;

// Blocks lidar Physics.Raycast against the mount mesh without joining the
// robot's dynamic rigidbody (non-convex mesh colliders are rejected there).
public class MountLidarCollider : MonoBehaviour
{
    private void Awake()
    {
        foreach (MeshFilter filter in GetComponentsInChildren<MeshFilter>(true))
        {
            if (filter.sharedMesh == null || filter.GetComponent<MeshCollider>() != null)
            {
                continue;
            }

            Rigidbody body = filter.GetComponent<Rigidbody>();
            if (body == null)
            {
                body = filter.gameObject.AddComponent<Rigidbody>();
            }

            body.isKinematic = true;
            body.useGravity = false;
            body.excludeLayers = ~0;

            MeshCollider collider = filter.gameObject.AddComponent<MeshCollider>();
            collider.sharedMesh = filter.sharedMesh;
            collider.convex = false;
            collider.excludeLayers = ~0;
        }
    }
}
