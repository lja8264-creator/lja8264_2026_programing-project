using System;
using System.Reflection;
using UnityEngine;

namespace MoraiParkingSignUi
{
    // Runs on a cloned custom prefab before MORAI's pool registers its object base.
    // The legacy bundle builder emits BoxColl_<bounds> without runtime components;
    // this player's preview path expects an exact BoxColl with those components.
    [DefaultExecutionOrder(32000)]
    public sealed class ParkingSignRuntimeAdapter : MonoBehaviour
    {
        private void Awake()
        {
            try { Configure(); }
            catch (Exception e) { Debug.LogError("[ParkingSignRuntimeAdapter] " + e); }
        }

        private void FixedUpdate() { EnforceFixedPhysics(); }
        public void EnforceFixedPhysics() { FreezePhysics(gameObject); }

        public static void FreezePhysics(GameObject root)
        {
            var bodies = root.GetComponentsInChildren<Rigidbody>(true);
            if (bodies.Length == 0) bodies = new[] { root.AddComponent<Rigidbody>() };
            foreach (var body in bodies)
            {
                body.useGravity = false;
                body.constraints = RigidbodyConstraints.FreezeAll;
                body.collisionDetectionMode = CollisionDetectionMode.Discrete;
                body.isKinematic = true;
            }
        }

        public bool Configure()
        {
            FreezePhysics(gameObject);
            Assembly runtime = null;
            foreach (var assembly in AppDomain.CurrentDomain.GetAssemblies())
                if (assembly.GetName().Name == "Assembly-CSharp") { runtime = assembly; break; }
            if (runtime == null || runtime.GetType("ObstacleBoxCollider") == null) return false;
            var boxType = runtime.GetType("ObstacleBoxCollider");
            var triggerType = runtime.GetType("ObstacleBoxColliderTrigger");
            Transform helper = null, trigger = null;
            foreach (var t in GetComponentsInChildren<Transform>(true))
            {
                if (t.name.StartsWith("BoxColl_", StringComparison.Ordinal) || t.name == "BoxColl") helper = t;
                if (t.name == "BoxCollTrigger") trigger = t;
            }
            if (helper == null || trigger == null || triggerType == null) return false;
            var collider = helper.GetComponent<BoxCollider>();
            if (collider == null) return false;
            Vector3 min = collider.center - collider.size * 0.5f;
            Vector3 max = collider.center + collider.size * 0.5f;
            // Keep the encoded helper for the legacy final-placement path, and add
            // the exact-name helper required by this player's preview path.
            if (helper.name.StartsWith("BoxColl_", StringComparison.Ordinal))
            {
                var metadata = helper;
                var alias = new GameObject("BoxColl");
                alias.transform.SetParent(metadata.parent, false);
                alias.transform.localPosition = metadata.localPosition;
                alias.transform.localRotation = metadata.localRotation;
                alias.transform.localScale = metadata.localScale;
                alias.AddComponent<MeshFilter>().sharedMesh = metadata.GetComponent<MeshFilter>().sharedMesh;
                alias.AddComponent<MeshRenderer>().sharedMaterial = metadata.GetComponent<MeshRenderer>().sharedMaterial;
                var aliasBox = alias.AddComponent<BoxCollider>();
                aliasBox.center = collider.center; aliasBox.size = collider.size;
                foreach (var c in metadata.GetComponents<Collider>()) c.enabled = false;
                helper = alias.transform;
            }
            var box = helper.GetComponent(boxType) ?? helper.gameObject.AddComponent(boxType);
            boxType.GetMethod("LoadMaterial").Invoke(box, null);
            boxType.GetMethod("SettingObstacleBoxColl").Invoke(box, new object[] { min, max });
            boxType.GetMethod("Recalculate").Invoke(box, new object[] { (min + max) * 0.5f, max - min, true });
            boxType.GetMethod("Initalize").Invoke(box, null);
            var triggerComponent = trigger.GetComponent(triggerType) ?? trigger.gameObject.AddComponent(triggerType);
            triggerType.GetMethod("SetBoxCollTrigger").Invoke(triggerComponent, new object[] { box });
            // OverlapBox's obstacle-only query assumes every hit on layer 28 has
            // ObstacleBoxCollider. A raw trigger on that layer becomes a null hit.
            trigger.gameObject.layer = 13;
            var renderer = helper.GetComponent<Renderer>();
            if (renderer != null) renderer.enabled = false;
            string boardColor = "missing";
            foreach (var r in GetComponentsInChildren<MeshRenderer>(true))
                if (r.name.Contains("Board") && r.sharedMaterial != null)
                    boardColor = r.sharedMaterial.color.ToString();
            Debug.Log("[ParkingSignRuntimeAdapter] collider ready: " + name + " board=" + boardColor);
            return true;
        }
    }
}
