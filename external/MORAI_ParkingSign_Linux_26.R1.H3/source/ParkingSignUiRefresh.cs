using System;
using System.Reflection;
using UnityEngine;

namespace MoraiParkingSignUi
{
    // Optional local compatibility module for the 26.R1.H3 Mono player.
    // Only changes the extra-object tab's active state; never spawns objects.
    public sealed class ParkingSignUiRefresh : MonoBehaviour
    {
        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        public static void Initialize()
        {
            var host = new GameObject("ParkingSignUiRefresh");
            DontDestroyOnLoad(host);
            host.AddComponent<ParkingSignUiRefresh>();
            Debug.Log("[ParkingSignUiRefresh] initialized");
        }

        private float nextRefresh;
        private void LateUpdate()
        {
            if (Time.unscaledTime < nextRefresh) return;
            nextRefresh = Time.unscaledTime + 0.25f;
            try { RefreshTabs(); }
            catch (Exception e) { Debug.LogWarning("[ParkingSignUiRefresh] " + e.GetType().Name); enabled = false; }
        }

        public static int RefreshTabs()
        {
            Type manager = null;
            Type dialogType = null;
            foreach (var assembly in AppDomain.CurrentDomain.GetAssemblies())
            {
                if (assembly.GetName().Name != "Assembly-CSharp") continue;
                manager = assembly.GetType("AssetBundles.AssetBundleManager");
                dialogType = assembly.GetType("DlgObjectEdit");
                break;
            }
            if (manager == null || dialogType == null) return 0;
            var countMethod = manager.GetMethod("GetExtraObjectCount", BindingFlags.Public | BindingFlags.Static);
            var toggleField = dialogType.GetField("m_toggleExtraObject", BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance);
            if (countMethod == null || toggleField == null) return 0;
            if ((int)countMethod.Invoke(null, null) <= 0) return 0;
            int restored = 0;
            foreach (var dialog in Resources.FindObjectsOfTypeAll(dialogType))
            {
                var component = dialog as Component;
                if (component == null || !component.gameObject.scene.IsValid() || !component.gameObject.scene.isLoaded) continue;
                var toggle = toggleField.GetValue(dialog) as Component;
                if (toggle == null || toggle.gameObject.activeSelf) continue;
                toggle.gameObject.SetActive(true);
                restored++;
            }
            if (restored > 0) Debug.Log("[ParkingSignUiRefresh] restored tabs=" + restored);
            return restored;
        }
    }
}
