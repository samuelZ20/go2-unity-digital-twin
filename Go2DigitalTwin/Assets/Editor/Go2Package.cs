// Exporta o projeto como .unitypackage para a entrega pública (etapa 8), em modo batch.
//
//   unity run <projeto> -- -nographics -executeMethod Go2Package.VerifyBatch
//   unity run <projeto> -- -nographics -executeMethod Go2Package.ExportBatch [-go2Out <arquivo>]
//   (-go2Out relativo é resolvido a partir da pasta do projeto Unity, Go2DigitalTwin/)
//
// O pacote leva tudo o que está em Assets/ (robô, cenas, scripts, física, configuração do ROS, XR
// e o sample XR Device Simulator do XRIT), menos o que está em Excluded. Pacotes do Package Manager
// (ROS-TCP-Connector, URDF Importer, XRIT, OpenXR) e ProjectSettings não vão num .unitypackage: o
// projeto que importa precisa deles antes (ver README.md, "Alternativa: importar o .unitypackage"). O teste de
// importação num projeto vazio é o scripts/test_unitypackage.sh.

using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Go2Package
{
    const string Tag = "[Go2Package]";
    internal const string DefaultOut = "../dist/Go2DigitalTwin.unitypackage"; // relativo ao projeto

    // Fora do pacote: a cena de exemplo vazia do template.
    static readonly string[] Excluded = { "Assets/Scenes/SampleScene.unity" };

    static readonly string[] Scenes =
    {
        "Assets/Scenes/Go2Twin.unity", "Assets/Scenes/Mirror.unity", "Assets/Scenes/Sim.unity", "Assets/Scenes/VR.unity",
    };

    // Pacotes que o projeto que importa precisa ter (Packages/manifest.json); conferidos no Verify.
    internal static readonly string[] RequiredPackages =
    {
        "com.unity.robotics.ros-tcp-connector", "com.unity.robotics.urdf-importer",
        "com.unity.xr.interaction.toolkit", "com.unity.xr.openxr",
    };

    static string[] Contents() =>
        AssetDatabase.GetAllAssetPaths()
            .Where(p => p.StartsWith("Assets/", StringComparison.Ordinal) && !AssetDatabase.IsValidFolder(p))
            .Where(p => !Excluded.Contains(p))
            .OrderBy(p => p, StringComparer.Ordinal)
            .ToArray();

    // Confere que as cenas e tudo de que dependem estão no pacote ou num pacote do Package Manager
    // listado em RequiredPackages (ou embutido na Unity). Lança exceção se algo faltar.
    public static string[] Verify()
    {
        var contents = Contents();
        var set = contents.ToHashSet();
        foreach (var s in Scenes)
            if (!set.Contains(s)) throw new Exception($"{Tag} cena {s} fora do pacote");

        var deps = AssetDatabase.GetDependencies(Scenes, true);
        var missing = deps.Where(d => d.StartsWith("Assets/", StringComparison.Ordinal) && !set.Contains(d)).ToArray();
        var packages = deps.Where(d => d.StartsWith("Packages/", StringComparison.Ordinal))
                           .Select(d => d.Split('/')[1]).Distinct().OrderBy(p => p).ToArray();
        var unexpected = packages.Where(p => !RequiredPackages.Contains(p) && !IsBuiltIn(p)).ToArray();
        long bytes = contents.Sum(p => new FileInfo(p).Length);

        Debug.Log($"{Tag} Verificação: arquivos={contents.Length} tamanho={bytes / 1048576.0:F1} MiB " +
                  $"dependenciasDasCenas={deps.Length} foraDoPacote={missing.Length}");
        Debug.Log($"{Tag} Pacotes usados pelas cenas: {string.Join(", ", packages)}");
        foreach (var m in missing) Debug.LogError($"{Tag} Dependência fora do pacote: {m}");
        foreach (var u in unexpected) Debug.LogError($"{Tag} Pacote não listado em RequiredPackages: {u}");
        int broken = Scenes.Sum(CheckScene);
        if (missing.Length > 0 || unexpected.Length > 0 || broken > 0) throw new Exception($"{Tag} pacote incompleto");
        return contents;
    }

    // Abre a cena e conta scripts ausentes e malhas nulas (o que quebra quando falta um pacote ou asset).
    static int CheckScene(string path)
    {
        var scene = EditorSceneManager.OpenScene(path, OpenSceneMode.Single);
        var all = scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)).ToArray();
        int scripts = all.Sum(t => GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject));
        int meshes = all.Count(t => t.TryGetComponent<MeshFilter>(out var mf) && mf.sharedMesh == null);
        Debug.Log($"{Tag} Cena {path}: objetos={all.Length} scriptsAusentes={scripts} malhasNulas={meshes}");
        return scripts + meshes;
    }

    // Pacotes que vêm com qualquer projeto 2022.3 ou entram como dependência dos obrigatórios.
    static bool IsBuiltIn(string p) =>
        p.StartsWith("com.unity.modules.", StringComparison.Ordinal) ||
        p is "com.unity.ugui" or "com.unity.textmeshpro" or "com.unity.inputsystem" or "com.unity.xr.core-utils"
          or "com.unity.xr.management" or "com.unity.xr.legacyinputhelpers" or "com.unity.mathematics";

    public static void Export(string outPath)
    {
        var contents = Verify();
        Directory.CreateDirectory(Path.GetDirectoryName(outPath));
        if (File.Exists(outPath)) File.Delete(outPath);
        AssetDatabase.ExportPackage(contents, outPath, ExportPackageOptions.Default);
        var info = new FileInfo(outPath);
        if (!info.Exists || info.Length < 1024) throw new Exception($"{Tag} exportação falhou: {outPath}");
        Debug.Log($"{Tag} Pacote salvo em {outPath} ({info.Length / 1048576.0:F1} MiB, {contents.Length} arquivos)");
    }

    // ---- Pontos de entrada para -executeMethod ----

    public static void VerifyBatch() => Go2Importer.Run(() => Verify());

    public static void ExportBatch()
    {
        string outPath = Go2Importer.Arg("-go2Out") ?? Path.GetFullPath(Path.Combine(Application.dataPath, "..", DefaultOut));
        Go2Importer.Run(() => Export(Path.GetFullPath(outPath)));
    }
}
