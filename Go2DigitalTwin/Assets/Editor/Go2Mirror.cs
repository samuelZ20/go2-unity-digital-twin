// Modo Mirror em modo batch: configura o ROS-TCP-Connector para ROS 2, monta a cena Mirror,
// verifica a cena e roda um teste de integração em Play.
//
//   unity run <projeto> -- -nographics -executeMethod Go2Mirror.BuildMirrorBatch
//   unity run <projeto> -- -nographics -executeMethod Go2Mirror.VerifyMirrorBatch
//   unity run <projeto> -- -executeMethod Go2Mirror.PlayTestBatch    (com scripts/run_mirror.sh rodando)
//
// BuildMirrorBatch:
// - acrescenta o define "ROS2" ao PlayerSettings (Standalone), que é o que o menu
//   Robotics > ROS Settings faz ao trocar o protocolo; sem ele o connector serializa em ROS 1;
// - cria/atualiza Assets/Resources/ROSConnectionPrefab.prefab (127.0.0.1:10000), o mesmo asset
//   que a janela ROS Settings edita;
// - abre a cena Go2Twin (robô já importado), acrescenta ROSConnection, MirrorController e a câmera
//   que segue o robô, e salva como Assets/Scenes/Mirror.unity (a Go2Twin não é alterada).
//
// As mensagens sensor_msgs/JointState, nav_msgs/Odometry, geometry_msgs, std_msgs/Header e
// builtin_interfaces/Time já vêm no pacote v0.7.0 (RosMessageTypes.*); o Header e o Time têm
// "#if !ROS2" para tirar o seq e usar o stamp do ROS 2. Nada precisou ser gerado.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using Unity.Robotics.UrdfImporter;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Go2Mirror
{
    internal const string MirrorScenePath = "Assets/Scenes/Mirror.unity";
    const string PrefabPath = "Assets/Resources/ROSConnectionPrefab.prefab";
    const string RosIP = "127.0.0.1";
    const int RosPort = 10000;
    const string Ros2Define = "ROS2";
    internal const string Tag = "[Go2Mirror]";
    static readonly BuildTargetGroup[] DefineGroups = { BuildTargetGroup.Standalone };

#if ROS2
    const bool CompiledWithRos2 = true;
#else
    const bool CompiledWithRos2 = false;
#endif

    // ---- ROS Settings ----

    [MenuItem("Go2/Configurar ROS 2 (ROS-TCP-Connector)")]
    public static void SetupRos()
    {
        var groups = DefineGroups.Append(EditorUserBuildSettings.selectedBuildTargetGroup).Distinct();
        foreach (var g in groups)
        {
            var defines = PlayerSettings.GetScriptingDefineSymbolsForGroup(g)
                .Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries).ToList();
            if (defines.Contains(Ros2Define)) continue;
            defines.Add(Ros2Define);
            PlayerSettings.SetScriptingDefineSymbolsForGroup(g, string.Join(";", defines));
            Debug.Log($"{Tag} Define '{Ros2Define}' adicionado em {g} (a Unity recompila os scripts)");
        }

        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
        if (prefab == null)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(PrefabPath));
            var tmp = new GameObject("ROSConnection");
            tmp.AddComponent<ROSConnection>();
            prefab = PrefabUtility.SaveAsPrefabAsset(tmp, PrefabPath);
            UnityEngine.Object.DestroyImmediate(tmp);
        }
        var conn = prefab.GetComponent<ROSConnection>();
        conn.RosIPAddress = RosIP;
        conn.RosPort = RosPort;
        conn.ConnectOnStart = true;
        conn.ShowHud = true;
        conn.listenForTFMessages = false; // o espelho usa /odom; não precisa assinar /tf
        EditorUtility.SetDirty(prefab);
        AssetDatabase.SaveAssets();
        Debug.Log($"{Tag} {PrefabPath}: {conn.RosIPAddress}:{conn.RosPort} connectOnStart={conn.ConnectOnStart}");
    }

    // ---- Cena Mirror ----

    [MenuItem("Go2/Montar cena Mirror")]
    public static void BuildMirror()
    {
        SetupRos();

        var scene = EditorSceneManager.OpenScene(Go2Importer.ScenePath, OpenSceneMode.Single);
        var robot = scene.GetRootGameObjects().FirstOrDefault(g => g.GetComponent<UrdfRobot>() != null);
        if (robot == null) throw new Exception($"{Tag} Robô (UrdfRobot) não encontrado em {Go2Importer.ScenePath}");

        var baseAB = robot.GetComponentsInChildren<ArticulationBody>(true).FirstOrDefault(a => a.isRoot);
        if (baseAB == null || baseAB.name != "base")
            throw new Exception($"{Tag} ArticulationBody raiz 'base' não encontrado");
        baseAB.immovable = true;

        // O Controller do URDF Importer (teclado) brigaria com o espelho.
        var ctrl = robot.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
        if (ctrl != null) ctrl.enabled = false;

        // ROSConnection na cena, como instância do prefab de configurações.
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
        var rosGo = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
        rosGo.name = "ROSConnection";

        var mirrorGo = new GameObject("Mirror");
        var mc = mirrorGo.AddComponent<MirrorController>();
        mc.rootBody = baseAB;
        mc.mirrorMode = true;
        mc.BuildJointMap();
        Debug.Log($"{Tag} Juntas mapeadas ({mc.MappedJointCount}): {string.Join(", ", mc.MappedJointNames)}");

        var cam = Camera.main;
        if (cam != null)
        {
            var follow = cam.gameObject.AddComponent<MirrorCameraFollow>();
            follow.target = baseAB.transform;
            cam.transform.position = baseAB.transform.position + follow.offset;
            cam.transform.LookAt(baseAB.transform.position);
        }

        Go2Sensors.AddSensors(scene, baseAB);

        if (!EditorSceneManager.SaveScene(scene, MirrorScenePath))
            throw new Exception($"{Tag} Falha ao salvar {MirrorScenePath}");
        if (!EditorBuildSettings.scenes.Any(s => s.path == MirrorScenePath))
            EditorBuildSettings.scenes = EditorBuildSettings.scenes
                .Append(new EditorBuildSettingsScene(MirrorScenePath, true)).ToArray();
        AssetDatabase.SaveAssets();
        Debug.Log($"{Tag} Cena salva em {MirrorScenePath}; Build Settings: " +
                  string.Join(", ", EditorBuildSettings.scenes.Select(s => s.path)));
    }

    // Confere a cena Mirror e as configurações do ROS. Lança exceção se algo estiver errado.
    public static void VerifyMirror()
    {
        var problems = new List<string>();
        void Check(bool ok, string msg) { if (!ok) problems.Add(msg); }

        Check(File.Exists(MirrorScenePath), $"cena {MirrorScenePath} não existe");
        if (problems.Count > 0) throw new Exception($"{Tag} {problems[0]}");

        var scene = EditorSceneManager.OpenScene(MirrorScenePath, OpenSceneMode.Single);
        var all = scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)).ToArray();
        int missing = all.Sum(t => GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject));
        Check(missing == 0, $"{missing} scripts ausentes");

        var mcs = all.Select(t => t.GetComponent<MirrorController>()).Where(c => c != null).ToArray();
        Check(mcs.Length == 1, $"{mcs.Length} MirrorController na cena (esperado 1)");
        var mc = mcs.FirstOrDefault();
        if (mc != null)
        {
            Check(mc.rootBody != null && mc.rootBody.name == "base", "rootBody não é o link 'base'");
            Check(mc.rootBody != null && mc.rootBody.isRoot && mc.rootBody.immovable, "raiz não é immovable");
            var mapped = mc.MappedJointNames.ToArray();
            var faltando = MirrorController.Go2JointNames.Except(mapped).ToArray();
            Check(faltando.Length == 0 && mapped.Length == 12, $"juntas não mapeadas: {string.Join(",", faltando)}");
            foreach (var n in MirrorController.Go2JointNames)
                Check(mc.TryGetJoint(n, out var ab) && ab.jointType == ArticulationJointType.RevoluteJoint,
                      $"junta {n} sem ArticulationBody revoluto");
            Debug.Log($"{Tag} MirrorController: mirrorMode={mc.mirrorMode} raiz={mc.rootBody?.name} " +
                      $"immovable={mc.rootBody?.immovable} juntas={mapped.Length}");
            var ctrl = mc.rootBody?.transform.root.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
            Check(ctrl == null || !ctrl.enabled, "Controller do URDF Importer ativo");
        }

        Go2Sensors.Check(all, problems);

        var conns = all.Select(t => t.GetComponent<ROSConnection>()).Where(c => c != null).ToArray();
        Check(conns.Length == 1, $"{conns.Length} ROSConnection na cena (esperado 1)");
        foreach (var c in conns)
            Check(c.RosIPAddress == RosIP && c.RosPort == RosPort && c.ConnectOnStart,
                  $"ROSConnection da cena = {c.RosIPAddress}:{c.RosPort}");
        var prefabConn = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath)?.GetComponent<ROSConnection>();
        Check(prefabConn != null && prefabConn.RosIPAddress == RosIP && prefabConn.RosPort == RosPort,
              $"{PrefabPath} ausente ou com IP/porta errados");

        string defines = PlayerSettings.GetScriptingDefineSymbolsForGroup(BuildTargetGroup.Standalone);
        bool hasDefine = defines.Split(';').Contains(Ros2Define);
        Check(hasDefine, "define ROS2 ausente no Standalone");
        Check(CompiledWithRos2, "scripts compilados sem o define ROS2 (rode de novo depois da recompilação)");
        Check(EditorBuildSettings.scenes.Any(s => s.path == MirrorScenePath && s.enabled), "Mirror fora do Build Settings");

        Debug.Log($"{Tag} Verificação Mirror: protocolo={(CompiledWithRos2 ? "ROS2" : "ROS1")} " +
                  $"defines(Standalone)='{defines}' ROS={prefabConn?.RosIPAddress}:{prefabConn?.RosPort} " +
                  $"cam={(all.Any(t => t.GetComponent<MirrorCameraFollow>() != null) ? "segue" : "fixa")} " +
                  $"build=[{string.Join(", ", EditorBuildSettings.scenes.Select(s => s.path))}]");
        if (problems.Count > 0)
            throw new Exception($"{Tag} Cena Mirror com problemas: {string.Join("; ", problems)}");
        Debug.Log($"{Tag} Verificação Mirror OK");
    }

    // ---- Pontos de entrada para -executeMethod ----

    public static void SetupRosBatch() => Go2Importer.Run(SetupRos);

    public static void BuildMirrorBatch() => Go2Importer.Run(BuildMirror);

    public static void VerifyMirrorBatch() => Go2Importer.Run(VerifyMirror);

    // Entra em Play na cena Mirror, coleta amostras por alguns segundos e sai (ver Go2MirrorPlayTest).
    // Opções: -mirrorSeconds <s> (padrão 12), -mirrorOut <png> (padrão docs/img/mirror.png; só com GPU).
    public static void PlayTestBatch()
    {
        try
        {
            float secs = float.TryParse(Go2Importer.Arg("-mirrorSeconds"), System.Globalization.NumberStyles.Float,
                                        System.Globalization.CultureInfo.InvariantCulture, out var s) ? s : 12f;
            string png = Go2Importer.Arg("-mirrorOut") ??
                         Path.GetFullPath(Path.Combine(Application.dataPath, "../../docs/img/mirror.png"));
            Go2MirrorPlayTest.Begin(secs, png);
        }
        catch (Exception e)
        {
            Debug.LogError($"{Tag} FALHA: {e}");
            EditorApplication.Exit(1);
        }
    }
}

// Teste de integração em Play. Sobrevive ao domain reload da entrada em Play via SessionState.
[InitializeOnLoad]
static class Go2MirrorPlayTest
{
    const string KeyActive = "Go2MirrorPlayTest.active";
    const string KeySeconds = "Go2MirrorPlayTest.seconds";
    const string KeyPng = "Go2MirrorPlayTest.png";
    const string KeyRequested = "Go2MirrorPlayTest.requested";
    const string Tag = Go2Mirror.Tag;
    const float Warmup = 3f;      // conexão + primeiras mensagens
    const float MinHz = 30f;

    static double s_PlayStart = -1;
    static int s_Samples;
    static float s_MinJointHz = float.MaxValue, s_MinOdomHz = float.MaxValue;
    static float s_MaxPosErr, s_MaxRotErr, s_MaxHeadErr, s_MaxJointErr, s_MaxGeoErr;
    static readonly List<string> s_Failures = new List<string>();
    static Dictionary<string, Vector3> s_Axes;

    static Go2MirrorPlayTest()
    {
        if (SessionState.GetBool(KeyActive, false))
            EditorApplication.update += Tick;
    }

    public static void Begin(float seconds, string png)
    {
        EditorSceneManager.OpenScene(Go2Mirror.MirrorScenePath, OpenSceneMode.Single);
        SessionState.SetBool(KeyActive, true);
        SessionState.SetFloat(KeySeconds, seconds);
        SessionState.SetString(KeyPng, png);
        SessionState.SetFloat(KeyRequested, (float)EditorApplication.timeSinceStartup);
        EditorApplication.update += Tick;
        Debug.Log($"{Tag} Entrando em Play por {seconds:F0} s");
        EditorApplication.isPlaying = true;
    }

    static void Tick()
    {
        double now = EditorApplication.timeSinceStartup;
        if (!EditorApplication.isPlaying)
        {
            if (now - SessionState.GetFloat(KeyRequested, (float)now) > 120)
                Finish("não entrou em Play em 120 s");
            return;
        }
        if (s_PlayStart < 0)
        {
            s_PlayStart = now;
            Application.targetFrameRate = 60; // sem isso o batch roda sem limite de quadros
            Debug.Log($"{Tag} Em Play (gráficos: {SystemInfo.graphicsDeviceType})");
        }

        float total = SessionState.GetFloat(KeySeconds, 12f);
        double t = now - s_PlayStart;
        // Uma amostra a cada 2 s depois do aquecimento.
        if (t >= Warmup + 2f * s_Samples && t <= total + 0.5)
        {
            Sample((float)t);
            s_Samples++;
        }
        if (t > total) Finish(null);
    }

    static void Sample(float t)
    {
        var mc = UnityEngine.Object.FindObjectOfType<MirrorController>();
        if (mc == null) { s_Failures.Add("MirrorController não encontrado em Play"); return; }
        float jhz = mc.JointHz, ohz = mc.OdomHz;
        s_MinJointHz = Mathf.Min(s_MinJointHz, jhz);
        s_MinOdomHz = Mathf.Min(s_MinOdomHz, ohz);
        Debug.Log($"{Tag} t={t:F1}s taxa /joint_states={jhz:F1} Hz /odom={ohz:F1} Hz");

        var odom = mc.AppliedOdomMsg;
        var js = mc.AppliedJointMsg;
        if (odom == null || js == null)
        {
            s_Failures.Add($"t={t:F1}s sem mensagens aplicadas (odom={odom != null} joints={js != null}); " +
                           "o scripts/run_mirror.sh está rodando?");
            return;
        }

        // Pose: conversão escrita à mão (FLU -> RUF), independente do ROSGeometry.
        var p = odom.pose.pose.position;
        var q = odom.pose.pose.orientation;
        var expPos = new Vector3(-(float)p.y, (float)p.z, (float)p.x);
        var expRot = new Quaternion(-(float)q.y, (float)q.z, (float)q.x, -(float)q.w);
        var baseT = mc.rootBody.transform;
        float posErr = Vector3.Distance(baseT.position, expPos);
        float rotErr = Quaternion.Angle(baseT.rotation, expRot);
        double yawRos = Math.Atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * Mathf.Rad2Deg;
        Vector3 fwd = baseT.forward;
        double yawUnity = -Math.Atan2(fwd.x, fwd.z) * Mathf.Rad2Deg; // heading na Unity, no sentido do ROS

        // Cabeça: no URDF fica em (0.285, 0, 0.01) do base. Gira com o quaternion do ROS (álgebra de
        // Hamilton, igual nos dois lados), converte para a Unity e compara com a posição real.
        var head = baseT.root.GetComponentsInChildren<Transform>(true).FirstOrDefault(x => x.name == "Head_upper");
        float headErr = 0f;
        if (head != null)
        {
            var vRos = new Quaternion((float)q.x, (float)q.y, (float)q.z, (float)q.w) * new Vector3(0.285f, 0f, 0.01f);
            var expHead = new Vector3(-vRos.y, vRos.z, vRos.x);
            headErr = Vector3.Distance(head.position - baseT.position, expHead);
        }
        s_MaxPosErr = Mathf.Max(s_MaxPosErr, posErr);
        s_MaxRotErr = Mathf.Max(s_MaxRotErr, rotErr);
        s_MaxHeadErr = Mathf.Max(s_MaxHeadErr, headErr);
        Debug.Log($"{Tag}   /odom FLU p=({p.x:F3}, {p.y:F3}, {p.z:F3}) -> esperado Unity {expPos:F3} | base Unity {baseT.position:F3} " +
                  $"| erro pos={posErr * 1000f:F1} mm rot={rotErr:F2}° | yaw ROS={yawRos:F1}° yaw Unity={yawUnity:F1}° | erro cabeça={headErr * 1000f:F1} mm");

        // Juntas: valor recebido x jointPosition x ângulo medido nos Transforms (rotação relativa
        // filho/pai convertida para FLU e projetada no eixo do URDF).
        if (s_Axes == null) s_Axes = ReadAxes();
        var sb = new System.Text.StringBuilder();
        for (int i = 0; i < js.name.Length; i++)
        {
            if (!mc.TryGetJoint(js.name[i], out var ab)) { s_Failures.Add($"junta {js.name[i]} não mapeada"); continue; }
            float qRos = (float)js.position[i];
            float qAb = ab.jointPosition[0];
            float qGeo = MeasuredAngle(ab.transform, s_Axes[js.name[i]]);
            s_MaxJointErr = Mathf.Max(s_MaxJointErr, Mathf.Abs(qAb - qRos));
            s_MaxGeoErr = Mathf.Max(s_MaxGeoErr, Mathf.Abs(qGeo - qRos));
            if (js.name[i] == "FL_hip_joint" || js.name[i] == "FL_thigh_joint" || js.name[i] == "FL_calf_joint" ||
                js.name[i] == "RR_thigh_joint")
                sb.Append($" {js.name[i]}: ros={qRos:F3} ab={qAb:F3} geo={qGeo:F3};");
        }
        float footMin = baseT.root.GetComponentsInChildren<Transform>(true)
            .Where(x => x.name.EndsWith("_foot")).Select(x => x.position.y).DefaultIfEmpty(float.NaN).Min();
        Debug.Log($"{Tag}   juntas [rad]:{sb} | pé mais baixo y={footMin:F3} m");
    }

    // Ângulo da junta medido nos Transforms, no sentido do eixo do URDF (as juntas do Go2 têm rpy=0,
    // então a rotação relativa em repouso é a identidade).
    static float MeasuredAngle(Transform child, Vector3 axisRos)
    {
        Quaternion rel = Quaternion.Inverse(child.parent.rotation) * child.rotation;
        Quaternion r = FLU.ConvertFromRUF(rel);
        if (r.w < 0) r = new Quaternion(-r.x, -r.y, -r.z, -r.w);
        float s = Vector3.Dot(new Vector3(r.x, r.y, r.z), axisRos.normalized);
        return 2f * Mathf.Atan2(s, r.w);
    }

    static Dictionary<string, Vector3> ReadAxes()
    {
        var doc = XDocument.Load(Go2Importer.UrdfPath);
        var d = new Dictionary<string, Vector3>();
        foreach (var j in doc.Root.Elements("joint"))
        {
            var axis = j.Element("axis")?.Attribute("xyz")?.Value;
            if (axis == null) continue;
            var v = axis.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries)
                        .Select(x => float.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
            d[j.Attribute("name").Value] = new Vector3(v[0], v[1], v[2]);
        }
        return d;
    }

    static void Finish(string error)
    {
        EditorApplication.update -= Tick;
        SessionState.EraseBool(KeyActive);
        if (error != null) s_Failures.Add(error);

        if (error == null)
        {
            if (s_Samples == 0) s_Failures.Add("nenhuma amostra coletada (aumente -mirrorSeconds)");
            if (s_MinJointHz < MinHz) s_Failures.Add($"taxa mínima /joint_states {s_MinJointHz:F1} Hz < {MinHz}");
            if (s_MinOdomHz < MinHz) s_Failures.Add($"taxa mínima /odom {s_MinOdomHz:F1} Hz < {MinHz}");
            if (s_MaxPosErr > 0.005f) s_Failures.Add($"erro de posição do base {s_MaxPosErr * 1000f:F1} mm");
            if (s_MaxRotErr > 1f) s_Failures.Add($"erro de rotação do base {s_MaxRotErr:F2}°");
            if (s_MaxHeadErr > 0.005f) s_Failures.Add($"cabeça fora do lugar ({s_MaxHeadErr * 1000f:F1} mm): corpo girado?");
            if (s_MaxJointErr > 0.01f) s_Failures.Add($"jointPosition difere do /joint_states ({s_MaxJointErr:F3} rad)");
            if (s_MaxGeoErr > 0.02f) s_Failures.Add($"ângulo medido difere do /joint_states ({s_MaxGeoErr:F3} rad): sinal invertido?");
            TryCapture(SessionState.GetString(KeyPng, ""));
        }

        Debug.Log($"{Tag} Resumo: amostras={s_Samples} taxa mín /joint_states={s_MinJointHz:F1} Hz /odom={s_MinOdomHz:F1} Hz " +
                  $"| erro máx pos={s_MaxPosErr * 1000f:F1} mm rot={s_MaxRotErr:F2}° cabeça={s_MaxHeadErr * 1000f:F1} mm " +
                  $"| juntas: |ab-ros|máx={s_MaxJointErr:F4} rad |geo-ros|máx={s_MaxGeoErr:F4} rad");
        if (s_Failures.Count > 0)
        {
            Debug.LogError($"{Tag} TESTE FALHOU: {string.Join("; ", s_Failures)}");
            EditorApplication.Exit(1);
        }
        else
        {
            Debug.Log($"{Tag} TESTE OK");
            EditorApplication.Exit(0);
        }
    }

    static void TryCapture(string png)
    {
        if (string.IsNullOrEmpty(png) || SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
        {
            Debug.Log($"{Tag} Sem GPU (-nographics): captura pulada");
            return;
        }
        var cam = Camera.main;
        if (cam == null) return;
        const int w = 1280, h = 720;
        var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32) { antiAliasing = 4 };
        var prev = cam.targetTexture;
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
        tex.Apply();
        cam.targetTexture = prev;
        RenderTexture.active = null;
        Directory.CreateDirectory(Path.GetDirectoryName(png));
        File.WriteAllBytes(png, tex.EncodeToPNG());
        UnityEngine.Object.DestroyImmediate(tex);
        rt.Release();
        Debug.Log($"{Tag} Captura salva em {png}");
    }
}
