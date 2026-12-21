// Importa o Unitree Go2 a partir do URDF e monta a cena Go2Twin, em modo batch.
//
//   unity run <projeto> -- -nographics -executeMethod Go2Importer.ImportBatch
//   unity run <projeto> -- -nographics -executeMethod Go2Importer.VerifyBatch
//   unity run <projeto> -- -executeMethod Go2Importer.CaptureBatch   (precisa de GPU, sem -nographics)
//
// Usa o pipeline do URDF Importer v0.5.2 (UrdfRobotExtensions). As etapas internas são chamadas
// por reflection só para corrigir a raiz dos caminhos package://: o importador usa a pasta do
// .urdf (go2_description/urdf) como raiz, mas o URDF referencia package://go2_description/dae/...,
// que precisa da raiz Assets/URDF. Sem isso, o importador abre um diálogo "Asset Not Found".

using System;
using System.IO;
using System.Linq;
using System.Reflection;
using Unity.Robotics.UrdfImporter;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

public static class Go2Importer
{
    internal const string UrdfPath = "Assets/URDF/go2_description/urdf/go2_description.urdf";
    const string PackageRoot = "Assets/URDF"; // pasta que contém go2_description/
    internal const string ScenePath = "Assets/Scenes/Go2Twin.unity";
    const string BaseLink = "base";
    const string Tag = "[Go2Import]";

    [MenuItem("Go2/Importar Go2 (URDF)")]
    public static void Import()
    {
        var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);

        // Luz sem sombras (projeto leve).
        foreach (var light in UnityEngine.Object.FindObjectsOfType<Light>())
            light.shadows = LightShadows.None;

        // Chão.
        var ground = GameObject.CreatePrimitive(PrimitiveType.Plane);
        ground.name = "Ground";
        ground.transform.localScale = new Vector3(2f, 1f, 2f); // 20 m x 20 m
        ground.GetComponent<MeshRenderer>().shadowCastingMode = ShadowCastingMode.Off;

        // Configuração pedida: eixo Y e Mesh Decomposer Unity.
        var settings = new ImportSettings
        {
            chosenAxis = ImportSettings.axisType.yAxis,
            convexMethod = ImportSettings.convexDecomposer.unity,
        };

        GameObject robot = CreateRobot(UrdfPath, settings);
        if (robot == null)
            throw new Exception($"{Tag} A importação do URDF não devolveu o robô.");

        // Base imóvel.
        var baseT = robot.GetComponentsInChildren<Transform>(true).FirstOrDefault(t => t.name == BaseLink);
        var baseAB = baseT ? baseT.GetComponent<ArticulationBody>() : null;
        if (baseAB == null)
            throw new Exception($"{Tag} ArticulationBody do link '{BaseLink}' não encontrado.");
        baseAB.immovable = true;
        Debug.Log($"{Tag} ArticulationBody '{BaseLink}' immovable={baseAB.immovable} isRoot={baseAB.isRoot}");

        // Apoia o robô no chão (pés em y=0) e enquadra a câmera.
        var renderers = robot.GetComponentsInChildren<Renderer>(true);
        if (renderers.Length > 0)
        {
            var b = Bounds(renderers);
            robot.transform.position += Vector3.up * (-b.min.y + 0.001f);
            b = Bounds(renderers);
            var cam = Camera.main;
            if (cam != null)
            {
                float d = Mathf.Max(b.size.x, b.size.y, b.size.z) * 2.2f;
                cam.transform.position = b.center + new Vector3(1.0f, 0.6f, -1.1f).normalized * d;
                cam.transform.LookAt(b.center);
                cam.nearClipPlane = 0.05f;
            }
            Debug.Log($"{Tag} Bounds do robô: centro={b.center:F3} tamanho={b.size:F3}");
        }

        Report(robot);

        Directory.CreateDirectory(Path.GetDirectoryName(ScenePath));
        if (!EditorSceneManager.SaveScene(scene, ScenePath))
            throw new Exception($"{Tag} Falha ao salvar {ScenePath}");
        // Go2Twin primeiro; mantém as outras cenas (ex.: Mirror) que já estavam no Build Settings.
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) }
            .Concat(EditorBuildSettings.scenes.Where(s => s.path != ScenePath)).ToArray();
        AssetDatabase.SaveAssets();
        Debug.Log($"{Tag} Cena salva em {ScenePath}");
    }

    // Mesmo fluxo de UrdfRobotExtensions.Create (modo Editor), com a raiz package:// corrigida.
    static GameObject CreateRobot(string urdf, ImportSettings settings)
    {
        const BindingFlags F = BindingFlags.NonPublic | BindingFlags.Static;
        var t = typeof(UrdfRobotExtensions);
        MethodInfo init = t.GetMethod("ImportPipelineInit", F);
        MethodInfo createObj = t.GetMethod("ImportPipelineCreateObject", F);
        MethodInfo step = t.GetMethod("ProcessJointStack", F);
        MethodInfo post = t.GetMethod("ImportPipelinePostCreate", F);
        if (init == null || createObj == null || step == null || post == null)
            throw new Exception($"{Tag} API interna do URDF Importer não encontrada (versão diferente de 0.5.2?)");

        UrdfGeometryCollision.BeginNewUrdfImport();
        object im = init.Invoke(null, new object[] { urdf, settings, false, false });
        if (im == null) return null;

        createObj.Invoke(null, new[] { im });                 // define a raiz como .../urdf
        UrdfAssetPathHandler.SetPackageRoot(PackageRoot);     // corrige para Assets/URDF
        Debug.Log($"{Tag} Raiz package:// = {UrdfAssetPathHandler.GetPackageRoot()}");

        while ((bool)step.Invoke(null, new[] { im })) { }
        post.Invoke(null, new[] { im });

        return (GameObject)im.GetType().GetField("robotGameObject").GetValue(im);
    }

    static void Report(GameObject robot)
    {
        var links = robot.GetComponentsInChildren<UrdfLink>(true);
        var joints = robot.GetComponentsInChildren<ArticulationBody>(true);
        var mfs = robot.GetComponentsInChildren<MeshFilter>(true);
        int visualMeshes = 0, missing = 0;
        foreach (var v in robot.GetComponentsInChildren<UrdfVisual>(true))
        {
            if (v.geometryType != GeometryTypes.Mesh) continue;
            bool ok = v.GetComponentsInChildren<MeshFilter>(true).Any(m => m.sharedMesh != null);
            if (ok) visualMeshes++; else { missing++; Debug.LogError($"{Tag} Malha visual ausente em {v.transform.parent?.parent?.name}/{v.name}"); }
        }
        var meshPaths = mfs.Where(m => m.sharedMesh != null)
                           .Select(m => AssetDatabase.GetAssetPath(m.sharedMesh))
                           .Where(p => !string.IsNullOrEmpty(p)).Distinct().OrderBy(p => p);
        Debug.Log($"{Tag} Links={links.Length} ArticulationBodies={joints.Length} VisuaisMalha={visualMeshes} MalhasAusentes={missing}");
        foreach (var p in meshPaths) Debug.Log($"{Tag} Malha usada: {p}");
    }

    static Bounds Bounds(Renderer[] rs)
    {
        var b = rs[0].bounds;
        foreach (var r in rs) b.Encapsulate(r.bounds);
        return b;
    }

    // Renderiza a Main Camera da cena Go2Twin para PNG.
    public static void Capture(string outPath, int w = 1600, int h = 900)
    {
        EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        var cam = Camera.main;
        if (cam == null) throw new Exception($"{Tag} Main Camera não encontrada");
        cam.clearFlags = CameraClearFlags.Skybox;
        var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32) { antiAliasing = 4 };
        var prevTarget = cam.targetTexture;
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
        tex.Apply();
        cam.targetTexture = prevTarget;
        RenderTexture.active = null;
        Directory.CreateDirectory(Path.GetDirectoryName(outPath));
        File.WriteAllBytes(outPath, tex.EncodeToPNG());
        UnityEngine.Object.DestroyImmediate(tex);
        rt.Release();
        Debug.Log($"{Tag} Captura salva em {outPath} ({w}x{h}) via {SystemInfo.graphicsDeviceType}");
    }

    // Abre a cena e confere malhas, scripts e a base imóvel. Lança exceção se algo faltar.
    public static void Verify()
    {
        var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        var all = scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)).ToArray();
        int nullMeshes = 0, missingScripts = 0;
        foreach (var t in all)
        {
            var mf = t.GetComponent<MeshFilter>();
            if (mf != null && mf.sharedMesh == null) { nullMeshes++; Debug.LogError($"{Tag} Malha nula em {t.name}"); }
            int ms = GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject);
            if (ms > 0) { missingScripts += ms; Debug.LogError($"{Tag} Script ausente em {t.name}"); }
        }
        var baseAB = all.FirstOrDefault(t => t.name == BaseLink)?.GetComponent<ArticulationBody>();
        bool immovable = baseAB != null && baseAB.immovable;
        var meshPaths = all.Select(t => t.GetComponent<MeshFilter>()).Where(m => m != null && m.sharedMesh != null)
                           .Select(m => AssetDatabase.GetAssetPath(m.sharedMesh)).Distinct().OrderBy(p => p).ToArray();
        Debug.Log($"{Tag} Verificação: objetos={all.Length} malhasNulas={nullMeshes} scriptsAusentes={missingScripts} baseImovel={immovable}");
        foreach (var p in meshPaths) Debug.Log($"{Tag} Malha na cena: {p}");
        if (nullMeshes > 0 || missingScripts > 0 || !immovable)
            throw new Exception($"{Tag} Cena com problemas");
    }

    // ---- Pontos de entrada para -executeMethod ----

    public static void ImportBatch() => Run(Import);

    public static void VerifyBatch() => Run(Verify);

    public static void CaptureBatch()
    {
        string outPath = Arg("-go2Out") ??
            Path.GetFullPath(Path.Combine(Application.dataPath, "../../docs/img/go2_importado.png"));
        Run(() => Capture(outPath));
    }

    internal static void Run(Action a)
    {
        try { a(); EditorApplication.Exit(0); }
        catch (Exception e)
        {
            Debug.LogError($"{Tag} FALHA: {(e is TargetInvocationException tie ? tie.InnerException : e)}");
            EditorApplication.Exit(1);
        }
    }

    internal static string Arg(string name)
    {
        var args = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(args, name);
        return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
    }
}
