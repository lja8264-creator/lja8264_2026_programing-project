using System;
using System.IO;
using System.Reflection;
using UnityEngine;
using UnityEditor;
public static class CheckMoraiExtra {
 public static void Run() {
  try {
   string managed="/home/a/MORAI/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/Project/Simulator/Simulator_v.R1.260701.H3_Linux/Simulator_Data/Managed";
   AppDomain.CurrentDomain.AssemblyResolve += (sender,args) => { string p=Path.Combine(managed,new AssemblyName(args.Name).Name+".dll"); return File.Exists(p)?Assembly.LoadFrom(p):null; };
   var asm=Assembly.LoadFrom(Path.Combine(managed,"Assembly-CSharp.dll"));
   var t=asm.GetType("AssetBundles.AssetBundleManager",true);
   t.GetField("m_AssetPathUrl",BindingFlags.Static|BindingFlags.NonPublic|BindingFlags.Public).SetValue(null,"/home/a/MORAI/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/Bundle/v.R1.260701.H3/");
   t.GetMethod("Initialize_ExtraList",BindingFlags.Static|BindingFlags.Public).Invoke(null,null);
   Debug.Log("MORAI_EXTRA_COUNT "+t.GetMethod("GetExtraObjectCount").Invoke(null,null));
   var names=(System.Collections.IEnumerable)t.GetMethod("GetExtraObjectNames").Invoke(null,null);
   foreach(var n in names)Debug.Log("MORAI_EXTRA_NAME "+n);

   var assetBundle=AssetBundle.LoadFromFile("/tmp/morai-parking-sign-build/Build/lin_extra/parking_sign.obstacle");
   var legacy=UnityEngine.Object.Instantiate(assetBundle.LoadAllAssets<GameObject>()[0]);
   UnityEngine.Object.DestroyImmediate(legacy.GetComponent<MoraiParkingSignUi.ParkingSignRuntimeAdapter>());
   var legacyType=asm.GetType("MoraiObjectBase",true);var legacyBase=legacy.AddComponent(legacyType);legacyType.GetMethod("Initialize").Invoke(legacyBase,null);
   if(legacyType.GetField("m_ObstacleBoxCollider").GetValue(legacyBase)!=null)throw new Exception("Legacy failure was not reproduced");
   Debug.Log("MORAI_LEGACY_PREVIEW_NULL_REPRODUCED");UnityEngine.Object.DestroyImmediate(legacy);
   var sign=UnityEngine.Object.Instantiate(assetBundle.LoadAllAssets<GameObject>()[0]);
   var stuffType=asm.GetType("StuffInfo",true);var stuff=sign.AddComponent(stuffType);
   stuffType.GetMethod("Initialize").Invoke(stuff,null);
   stuffType.GetMethod("ChangeColor").Invoke(stuff,new object[]{Color.white});
   if(!sign.GetComponent<MoraiParkingSignUi.ParkingSignRuntimeAdapter>().Configure())throw new Exception("Adapter configuration failed");
   var baseType=asm.GetType("MoraiObjectBase",true);
   var objectBase=sign.AddComponent(baseType);
   baseType.GetMethod("Initialize").Invoke(objectBase,null);
   var box=baseType.GetField("m_ObstacleBoxCollider").GetValue(objectBase);
   if(box==null)throw new Exception("Preview collider remains null");
   var size=(Vector3)box.GetType().GetMethod("GetSize").Invoke(box,null);
   if(size.x<=0 || size.y<=0)throw new Exception("Invalid preview bounds");
   baseType.GetMethod("SetLayer").Invoke(objectBase,new object[]{12,"Obstacle"});
   Physics.SyncTransforms();
   foreach(var c in sign.GetComponentsInChildren<Collider>(true))
    if(c.enabled && (c.gameObject.layer==28 || c.gameObject.layer==6) && c.GetComponent(asm.GetType("ObstacleBoxCollider"))==null)
     throw new Exception("Untyped collider in obstacle-only layer: "+c.name);
   var board=System.Linq.Enumerable.First(sign.GetComponentsInChildren<MeshRenderer>(),r=>r.name.Contains("Board"));
   var tex=board.sharedMaterial.mainTexture as Texture2D;
   if(tex==null || tex.GetPixel(0,0).r<0.95f || tex.GetPixel(0,0).g<0.95f || tex.GetPixel(0,0).b<0.95f)throw new Exception("Board is not white");
   foreach(var renderer in sign.GetComponentsInChildren<MeshRenderer>())
    if(renderer.name.StartsWith("Text_",StringComparison.Ordinal)) {
     var textTexture=renderer.sharedMaterial.mainTexture as Texture2D;
     if(textTexture==null || textTexture.GetPixel(0,0).grayscale>0.01f)throw new Exception("Text is not black: "+renderer.name);
    }
   var body=sign.GetComponent<Rigidbody>();
   if(body==null || body.useGravity || body.constraints!=RigidbodyConstraints.FreezeAll)throw new Exception("Sign is not fixed");
   var originalPosition=sign.transform.position;sign.transform.position=new Vector3(100,100,100);
   body.position=sign.transform.position;Physics.SyncTransforms();
   var position=body.position;var rotation=body.rotation;
   body.isKinematic=false; // Reproduce the player's post-placement dynamic override.
   bool auto=Physics.autoSimulation;Physics.autoSimulation=false;
   try {
    for(int step=0;step<100;step++) {body.isKinematic=false;body.AddForce(Vector3.one*1000,ForceMode.Acceleration);body.AddTorque(Vector3.one*1000,ForceMode.Acceleration);sign.GetComponent<MoraiParkingSignUi.ParkingSignRuntimeAdapter>().EnforceFixedPhysics();Physics.Simulate(0.02f);}
    if(Vector3.Distance(body.position,position)>0.0001f || Quaternion.Angle(body.rotation,rotation)>0.1f)throw new Exception("Sign moved or toppled under physics: position="+body.position+" expected="+position+" angle="+Quaternion.Angle(body.rotation,rotation));
   } finally {Physics.autoSimulation=auto;sign.transform.position=originalPosition;body.isKinematic=true;}
   Debug.Log("MORAI_STATIC_SIGN_OK: dynamic override plus 2 seconds of force and torque");
   Debug.Log("MORAI_WHITE_OVERWRITE_OK baked="+tex.GetPixel(0,0));
   typeof(BuildParkingSign).GetMethod("RenderPreview",BindingFlags.Static|BindingFlags.NonPublic).Invoke(null,new object[]{sign,"/tmp/morai-parking-sign-build"});
   Debug.Log("MORAI_PREVIEW_BASE_OK size="+size);
   UnityEngine.Object.DestroyImmediate(sign);assetBundle.Unload(true);
   var dialogType=asm.GetType("DlgObjectEdit",true);
   var toggleType=asm.GetType("MoraiUIToggle",true);
   var host=new GameObject("IsolatedTabTest");host.SetActive(false);
   var dialog=host.AddComponent(dialogType);
   var child=new GameObject("ExtraObjectTab");child.transform.SetParent(host.transform);child.SetActive(false);
   var toggle=child.AddComponent(toggleType);
   dialogType.GetField("m_toggleExtraObject",BindingFlags.Instance|BindingFlags.NonPublic).SetValue(dialog,toggle);
   int restored=MoraiParkingSignUi.ParkingSignUiRefresh.RefreshTabs();
   if(restored!=1 || !child.activeSelf)throw new Exception("Hidden tab was not restored");
   if(MoraiParkingSignUi.ParkingSignUiRefresh.RefreshTabs()!=0)throw new Exception("Refresh is not idempotent");

   ((System.Collections.IDictionary)t.GetField("m_listExtraAssetbundleName",BindingFlags.Public|BindingFlags.NonPublic|BindingFlags.Static).GetValue(null)).Clear();
   child.SetActive(false);
   if(MoraiParkingSignUi.ParkingSignUiRefresh.RefreshTabs()!=0 || child.activeSelf)throw new Exception("Empty registry enabled tab");
   Debug.Log("MORAI_UI_REFRESH_TEST_OK: hidden-tab restore, idempotence, empty-registry guard");
   UnityEngine.Object.DestroyImmediate(host);
   EditorApplication.Exit(0);
  } catch(Exception e) {Debug.LogException(e);EditorApplication.Exit(1);}
 }
}
