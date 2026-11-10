using System;
using System.IO;
using System.Linq;
using System.Reflection;
using UnityEditor;
using UnityEngine;

public static class BuildParkingSign
{
    private static void RenderPreview(GameObject instance, string output)
    {
        var cameraObject = new GameObject("PreviewCamera");
        var camera = cameraObject.AddComponent<Camera>();
        foreach (var t in instance.GetComponentsInChildren<Transform>(true)) t.gameObject.layer = 31;
        camera.cullingMask = 1 << 31;
        camera.clearFlags = CameraClearFlags.SolidColor;
        camera.backgroundColor = new Color(0.12f, 0.13f, 0.16f);
        camera.orthographic = true;
        camera.orthographicSize = 1.5f;
        cameraObject.transform.position = new Vector3(0, 1.3f, 6);
        cameraObject.transform.LookAt(new Vector3(0, 1.3f, 0));
        var lightObject = new GameObject("PreviewLight");
        var light = lightObject.AddComponent<Light>(); light.type = LightType.Directional; light.intensity = 1.2f;
        lightObject.transform.rotation = Quaternion.Euler(30, 180, 0);
        var target = new RenderTexture(768, 768, 24);
        camera.targetTexture = target;
        camera.Render();
        RenderTexture.active = target;
        var pixels = new Texture2D(768, 768, TextureFormat.RGB24, false);
        pixels.ReadPixels(new Rect(0, 0, 768, 768), 0, 0); pixels.Apply();
        File.WriteAllBytes(Path.Combine(output, "parking_sign_preview.png"), pixels.EncodeToPNG());
        RenderTexture.active = null; camera.targetTexture = null;
        UnityEngine.Object.DestroyImmediate(pixels); UnityEngine.Object.DestroyImmediate(target);
        UnityEngine.Object.DestroyImmediate(cameraObject); UnityEngine.Object.DestroyImmediate(lightObject);
    }
    public static void Run()
    {
        try
        {
            const string modelPath = "Assets/0_Master/99_CustomObjects/parking_sign/parking_sign.fbx";
            AssetDatabase.ImportAsset(modelPath, ImportAssetOptions.ForceSynchronousImport);
            var importer = (ModelImporter)AssetImporter.GetAtPath(modelPath);
            importer.globalScale = 0.25f;
            importer.isReadable = true;
            importer.SaveAndReimport();
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(modelPath);
            if (model == null) throw new Exception("FBX import failed");
            var editor = new AssetbundleEditor.ObjectEditor();
            editor.Init();
            typeof(AssetbundleEditor.ObjectEditor).GetMethod("CreateAsset", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(editor, null);
            const string prefabPath = "Assets/AssetBundle/obstacle/parking_sign.prefab";
            var contents = PrefabUtility.LoadPrefabContents(prefabPath);
            contents.AddComponent<MoraiParkingSignUi.ParkingSignRuntimeAdapter>();
            MoraiParkingSignUi.ParkingSignRuntimeAdapter.FreezePhysics(contents);
            const string materialFolder = "Assets/ParkingSignMaterials";
            Directory.CreateDirectory(materialFolder);
            var shader = Shader.Find("Standard");
            if (shader == null) throw new Exception("Standard shader unavailable");
            foreach (var r in contents.GetComponentsInChildren<MeshRenderer>(true))
            {
                if (r.name.StartsWith("BoxColl")) { r.enabled = false; continue; }
                Color color = r.name.StartsWith("Text_", StringComparison.Ordinal) ? Color.black :
                    r.name.Contains("Pole") ? new Color(0.45f, 0.48f, 0.52f) : Color.white;
                string key = r.name.StartsWith("Text_", StringComparison.Ordinal) ? "black" : r.name.Contains("Pole") ? "steel" : "white";
                string materialPath = materialFolder + "/" + key + ".mat";
                var material = AssetDatabase.LoadAssetAtPath<Material>(materialPath);
                if (material == null) { material = new Material(shader); AssetDatabase.CreateAsset(material, materialPath); }
                material.shader = shader;
                // MORAI StuffInfo.ChangeColor resets _Color to white at runtime.
                // Bake the intended color into albedo instead of relying on _Color.
                string texturePath = materialFolder + "/" + key + ".asset";
                var texture = AssetDatabase.LoadAssetAtPath<Texture2D>(texturePath);
                if (texture == null)
                {
                    texture = new Texture2D(4, 4, TextureFormat.RGBA32, false);
                    AssetDatabase.CreateAsset(texture, texturePath);
                }
                texture.SetPixels(Enumerable.Repeat(color, 16).ToArray()); texture.Apply();
                EditorUtility.SetDirty(texture);
                material.mainTexture = texture;
                material.color = Color.white;
                material.SetFloat("_Metallic", key == "steel" ? 0.4f : 0f);
                material.SetFloat("_Glossiness", 0.2f);
                EditorUtility.SetDirty(material);
                r.sharedMaterials = r.sharedMaterials.Select(m => material).ToArray();
            }
            var visible = contents.GetComponentsInChildren<MeshRenderer>().Where(r => r.enabled).ToArray();
            Bounds bounds = visible[0].bounds;
            foreach (var r in visible.Skip(1)) bounds.Encapsulate(r.bounds);
            if (bounds.size.x > 1.6f || bounds.size.y > 2.4f) throw new Exception("Unexpected sign dimensions: " + bounds);
            // The vendor bounds helper includes its own unit cube in the FBX bounds.
            // Recompute from visible geometry and put the poles on local ground.
            contents.transform.GetChild(0).localPosition -= Vector3.up * bounds.min.y;
            bounds = visible[0].bounds;
            foreach (var r in visible.Skip(1)) bounds.Encapsulate(r.bounds);
            foreach (var box in contents.GetComponentsInChildren<BoxCollider>(true))
            {
                Vector3 min = box.transform.InverseTransformPoint(bounds.min);
                Vector3 max = box.transform.InverseTransformPoint(bounds.max);
                box.center = (min + max) * 0.5f;
                box.size = max - min;
                if (box.name.StartsWith("BoxColl_"))
                    box.name = "BoxColl_" + max.ToString("F4", System.Globalization.CultureInfo.InvariantCulture) + "_" + min.ToString("F4", System.Globalization.CultureInfo.InvariantCulture);
                if (box.name == "BoxCollTrigger") box.isTrigger = true;
            }
            foreach (var collider in contents.GetComponentsInChildren<MeshCollider>(true))
                if (collider.sharedMesh == null) UnityEngine.Object.DestroyImmediate(collider);
            Debug.Log("SIGN_DIMENSIONS_METRES " + bounds.size + " groundY=" + bounds.min.y);
            PrefabUtility.SaveAsPrefabAsset(contents, prefabPath);
            PrefabUtility.UnloadPrefabContents(contents);
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(prefabPath);
            if (prefab == null) throw new Exception("MORAI prefab creation failed");
            var renderers = prefab.GetComponentsInChildren<MeshRenderer>();
            if (renderers.Length == 0) throw new Exception("No mesh renderers");
            foreach (var r in renderers)
                Debug.Log("SIGN_MESH " + r.name + " bounds=" + r.bounds + " materials=" + string.Join(",", r.sharedMaterials.Select(m => m == null ? "NULL" : m.name)));
            AssetDatabase.SaveAssets();
            string output = Path.Combine(Directory.GetCurrentDirectory(), "Build/lin_extra");
            Directory.CreateDirectory(output);
            var build = new AssetBundleBuild { assetBundleName = "parking_sign", assetBundleVariant = "obstacle", assetNames = new [] { prefabPath } };
            var manifest = BuildPipeline.BuildAssetBundles(output, new [] {build}, BuildAssetBundleOptions.ChunkBasedCompression, BuildTarget.StandaloneLinux64);
            if (manifest == null || !File.Exists(Path.Combine(output, "parking_sign.obstacle"))) throw new Exception("Linux bundle build failed");
            var bundle = AssetBundle.LoadFromFile(Path.Combine(output, "parking_sign.obstacle"));
            if (bundle == null) throw new Exception("Bundle reload failed");
            var loaded = bundle.LoadAllAssets<GameObject>();
            if (loaded.Length != 1 || loaded[0].GetComponentsInChildren<MeshRenderer>().Length == 0) throw new Exception("Bundle contents invalid");
            var instance = UnityEngine.Object.Instantiate(loaded[0]);
            foreach (var r in instance.GetComponentsInChildren<MeshRenderer>())
            {
                if (r.name.StartsWith("BoxColl") && r.enabled) throw new Exception("Visible collision helper");
                if (!r.name.StartsWith("BoxColl") && r.sharedMaterials.Any(m => m == null)) throw new Exception("Missing material");
            }
            foreach (var filter in instance.GetComponentsInChildren<MeshFilter>())
                if (!filter.name.StartsWith("BoxColl") && !filter.sharedMesh.isReadable) throw new Exception("Non-readable mesh: " + filter.name);
            RenderPreview(instance, output);
            UnityEngine.Object.DestroyImmediate(instance);
            Debug.Log("PARKING_SIGN_BUILD_OK " + output + " assets=" + string.Join(",", bundle.GetAllAssetNames()));
            bundle.Unload(true);
            EditorApplication.Exit(0);
        }
        catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(1); }
    }
}
