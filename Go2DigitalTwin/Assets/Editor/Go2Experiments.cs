// Experimentos da etapa 6 na Unity (docs/experimentos.md). Chamado pelo scripts/run_experiments.sh:
//
//   Unity -batchmode -nographics -projectPath <projeto> -logFile <log> -executeMethod Go2Experiments.RunBatch \
//         -stopFile <arquivo> [-maxSeconds 180]
//
// Abre a Sim.unity, entra em Play e acrescenta em tempo de execução um SimStatePublisher (pose da
// base e juntas em /unity/odom e /unity/joint_states), sem mudar a cena salva. O robô segue o
// /joint_commands do MuJoCo como no modo Sim normal; quem manda os comandos e grava o CSV é o nó
// go2_bridge/experiment_runner. Sai com código 0 quando o arquivo -stopFile aparece, ou com 1 se não
// chegar /joint_commands em 60 s ou depois de -maxSeconds (queda só gera aviso no log: no "sentar"
// a base desce de propósito).

using System;
using System.Globalization;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

[InitializeOnLoad]
public static class Go2Experiments
{
    const string Tag = "[Go2Exp]";
    const string KeyActive = "Go2Experiments.active";
    const string KeyRequested = "Go2Experiments.requested";
    const string KeyStop = "Go2Experiments.stopFile";
    const string KeyMax = "Go2Experiments.maxSeconds";

    static double s_PlayStart = -1;
    static SimStatePublisher s_Pub;
    static bool s_Fell;

    static Go2Experiments()
    {
        if (SessionState.GetBool(KeyActive, false)) EditorApplication.update += Tick;
    }

    public static void RunBatch()
    {
        try
        {
            string stop = Go2Importer.Arg("-stopFile");
            if (string.IsNullOrEmpty(stop)) throw new Exception("faltou -stopFile <arquivo>");
            float max = float.TryParse(Go2Importer.Arg("-maxSeconds"), NumberStyles.Float, CultureInfo.InvariantCulture, out var m) ? m : 180f;
            EditorSceneManager.OpenScene(Go2Sim.SimScenePath, OpenSceneMode.Single);
            SessionState.SetBool(KeyActive, true);
            SessionState.SetString(KeyStop, Path.GetFullPath(stop));
            SessionState.SetFloat(KeyMax, max);
            SessionState.SetFloat(KeyRequested, (float)EditorApplication.timeSinceStartup);
            EditorApplication.update += Tick;
            Debug.Log($"{Tag} Entrando em Play (para quando existir {stop}, no máximo {max} s)");
            EditorApplication.isPlaying = true;
        }
        catch (Exception e)
        {
            Debug.LogError($"{Tag} FALHA: {e}");
            EditorApplication.Exit(1);
        }
    }

    static void Tick()
    {
        double now = EditorApplication.timeSinceStartup;
        if (!EditorApplication.isPlaying)
        {
            if (now - SessionState.GetFloat(KeyRequested, (float)now) > 120) Finish("não entrou em Play em 120 s");
            return;
        }
        if (s_PlayStart < 0)
        {
            s_PlayStart = now;
            Application.targetFrameRate = 60;
            return; // deixa Awake/Start rodarem
        }
        var sc = UnityEngine.Object.FindObjectOfType<SimController>();
        if (sc == null || sc.Config == null) { Finish("SimController não encontrado/configurado em Play"); return; }
        if (s_Pub == null)
        {
            s_Pub = sc.gameObject.AddComponent<SimStatePublisher>();
            s_Pub.sim = sc;
            Debug.Log($"{Tag} Em Play (gráficos: {SystemInfo.graphicsDeviceType})");
        }
        double t = now - s_PlayStart;
        if (sc.CommandsReceived == 0 && t > 60) { Finish("nenhum /joint_commands em 60 s: o MuJoCo está rodando?"); return; }
        if (sc.CommandsReceived > 0 && sc.Fallen && !s_Fell)
        {
            s_Fell = true; // só avisa: no "sentar" a base desce de propósito; o CSV mostra a pose
            Debug.LogWarning($"{Tag} altura/inclinação abaixo do limite de queda em t={t:F1} s (altura {sc.BodyHeight:F3} m, inclinação {sc.TiltDeg:F1}°)");
        }
        if (File.Exists(SessionState.GetString(KeyStop, "")))
        {
            Debug.Log($"{Tag} Fim: {s_Pub.Published} estados publicados, tempo físico {Time.timeAsDouble:F1} s em {t:F1} s");
            Finish(null);
            return;
        }
        if (t > SessionState.GetFloat(KeyMax, 180f)) Finish($"passou de {SessionState.GetFloat(KeyMax, 180f)} s sem o arquivo de parada");
    }

    static void Finish(string error)
    {
        EditorApplication.update -= Tick;
        SessionState.EraseBool(KeyActive);
        if (error != null)
        {
            Debug.LogError($"{Tag} FALHOU: {error}");
            EditorApplication.Exit(1);
        }
        else
        {
            Debug.Log($"{Tag} OK");
            EditorApplication.Exit(0);
        }
    }
}
