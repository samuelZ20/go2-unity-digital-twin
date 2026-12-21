// Sensores do Go2 (câmera RGB-D e LIDAR 2D) nas cenas Mirror e Sim.
//
// - AddSensors: chamado pelo Go2Mirror.BuildMirror e pelo Go2Sim.BuildSim. Monta, como filhos do
//   link "base", a câmera RGB-D (RgbdCameraPublisher) e o LIDAR (LidarScanPublisher), e põe um anel
//   de pilares a 2,5 m da origem para os sensores terem o que ver.
// - Check: usado pelo VerifyMirror e pelo VerifySim.
// - PlayTestBatch: entra em Play (com GPU, sem -nographics), mede a taxa de publicação dos sensores,
//   confere tamanhos e valores e salva docs/img/sensor_rgb.png e docs/img/sensor_depth.png.
//
//   ~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -projectPath Go2DigitalTwin -logFile - \
//       -executeMethod Go2Sensors.PlayTestBatch [-sensorScene Mirror|Sim] [-sensorSeconds 20]
//   (com o ROS-TCP-Endpoint rodando: ros2 launch go2_bridge endpoint.launch.py)
//
// Montagem (frame do link "base", ROS FLU -> Unity RUF = (-y, z, x)):
//   câmera: ROS (0,33; 0; 0,045) m, olhando para a frente (x ROS = z Unity), perto da câmera
//           frontal do Go2 real; FOV vertical 45°, 0,1 a 10 m.
//   LIDAR:  ROS (0; 0; 0,15) m, acima do corpo, plano horizontal do corpo.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public static class Go2Sensors
{
    internal const string Tag = "[Go2Sensors]";
    const string DepthShaderName = "Hidden/Go2/DepthMeters";
    const string DepthShaderPath = "Assets/Scripts/Sensors/Go2DepthMeters.shader";
    internal const int Width = 320, Height = 240, Rays = 360;
    internal const float Rate = 10f;
    static readonly Vector3 CameraPosRos = new Vector3(0.33f, 0f, 0.045f);
    static readonly Vector3 LidarPosRos = new Vector3(0f, 0f, 0.15f);
    const float PillarRadius = 2.5f;
    const int PillarCount = 8;

    static Vector3 RosToUnity(Vector3 p) => new Vector3(-p.y, p.z, p.x);

    public static void AddSensors(Scene scene, ArticulationBody baseAB)
    {
        var shader = AssetDatabase.LoadAssetAtPath<Shader>(DepthShaderPath);
        if (shader == null || shader.name != DepthShaderName)
            throw new Exception($"{Tag} Shader {DepthShaderName} não encontrado em {DepthShaderPath}");

        var camGo = new GameObject("RgbdCamera");
        camGo.transform.SetParent(baseAB.transform, false);
        camGo.transform.localPosition = RosToUnity(CameraPosRos);
        camGo.transform.localRotation = Quaternion.identity;
        var cam = camGo.AddComponent<Camera>();
        cam.enabled = false;
        cam.fieldOfView = 45f;
        cam.nearClipPlane = 0.1f;
        cam.farClipPlane = 10f;
        cam.clearFlags = CameraClearFlags.Skybox;
        cam.allowHDR = false;
        cam.allowMSAA = false;
        var rgbd = camGo.AddComponent<RgbdCameraPublisher>();
        rgbd.width = Width;
        rgbd.height = Height;
        rgbd.rate = Rate;
        rgbd.depthShader = shader;

        var lidarGo = new GameObject("Lidar");
        lidarGo.transform.SetParent(baseAB.transform, false);
        lidarGo.transform.localPosition = RosToUnity(LidarPosRos);
        lidarGo.transform.localRotation = Quaternion.identity;
        var lidar = lidarGo.AddComponent<LidarScanPublisher>();
        lidar.rays = Rays;
        lidar.rate = Rate;
        lidar.ignoreRoot = baseAB.transform.root;

        var targets = new GameObject("SensorTargets");
        SceneManager.MoveGameObjectToScene(targets, scene);
        for (int i = 0; i < PillarCount; i++)
        {
            float a = i * 2f * Mathf.PI / PillarCount;
            var p = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            p.name = $"Pillar{i}";
            p.transform.SetParent(targets.transform, false);
            p.transform.localScale = new Vector3(0.2f, 0.5f, 0.2f); // 0,2 m de diâmetro, 1 m de altura
            p.transform.localPosition = new Vector3(PillarRadius * Mathf.Sin(a), 0.5f, PillarRadius * Mathf.Cos(a));
            p.isStatic = true;
        }
        Debug.Log($"{Tag} Câmera RGB-D {Width}x{Height} @ {Rate} Hz em base{RosToUnity(CameraPosRos)}, " +
                  $"LIDAR {Rays} raios @ {Rate} Hz em base{RosToUnity(LidarPosRos)}, {PillarCount} pilares a {PillarRadius} m");
    }

    // Confere os sensores de uma cena aberta. Acrescenta os problemas na lista.
    public static void Check(Transform[] all, List<string> problems)
    {
        void C(bool ok, string msg) { if (!ok) problems.Add($"sensores: {msg}"); }
        var cams = all.Select(t => t.GetComponent<RgbdCameraPublisher>()).Where(c => c != null).ToArray();
        var lidars = all.Select(t => t.GetComponent<LidarScanPublisher>()).Where(c => c != null).ToArray();
        C(cams.Length == 1, $"{cams.Length} RgbdCameraPublisher (esperado 1)");
        C(lidars.Length == 1, $"{lidars.Length} LidarScanPublisher (esperado 1)");
        var cam = cams.FirstOrDefault();
        if (cam != null)
        {
            var c = cam.GetComponent<Camera>();
            C(cam.transform.parent != null && cam.transform.parent.name == "base", "câmera fora do link base");
            C(cam.width == Width && cam.height == Height, $"câmera {cam.width}x{cam.height}");
            C(Mathf.Approximately(cam.rate, Rate), $"câmera a {cam.rate} Hz");
            C(cam.depthShader != null && cam.depthShader.name == DepthShaderName, "shader de profundidade ausente");
            C(cam.colorTopic == "/camera/color/image_raw" && cam.depthTopic == "/camera/depth/image_raw", "tópicos da câmera");
            C(!string.IsNullOrEmpty(cam.frameId), "câmera sem frame_id");
            C(c != null && !c.enabled && !c.CompareTag("MainCamera"), "câmera do sensor ligada ou marcada como MainCamera");
            Debug.Log($"{Tag} Câmera: {cam.width}x{cam.height} @ {cam.rate} Hz frame={cam.frameId} " +
                      $"pos(base)={cam.transform.localPosition:F3} fov={c?.fieldOfView} near/far={c?.nearClipPlane}/{c?.farClipPlane} " +
                      $"{cam.colorTopic} {cam.depthTopic}");
        }
        var lidar = lidars.FirstOrDefault();
        if (lidar != null)
        {
            C(lidar.transform.parent != null && lidar.transform.parent.name == "base", "LIDAR fora do link base");
            C(lidar.rays == Rays && Mathf.Approximately(lidar.rate, Rate), $"LIDAR {lidar.rays} raios @ {lidar.rate} Hz");
            C(lidar.topic == "/scan", $"tópico do LIDAR {lidar.topic}");
            C(lidar.ignoreRoot != null && lidar.transform.IsChildOf(lidar.ignoreRoot), "LIDAR sem ignoreRoot do robô");
            C(lidar.rangeMin > 0f && lidar.rangeMax > lidar.rangeMin, "range_min/range_max");
            Debug.Log($"{Tag} LIDAR: {lidar.rays} raios @ {lidar.rate} Hz frame={lidar.frameId} " +
                      $"pos(base)={lidar.transform.localPosition:F3} alcance={lidar.rangeMin}-{lidar.rangeMax} m {lidar.topic}");
        }
        int pillars = all.Count(t => t.name.StartsWith("Pillar") && t.parent != null && t.parent.name == "SensorTargets");
        C(pillars == PillarCount, $"{pillars} pilares (esperado {PillarCount})");
    }

    public static void PlayTestBatch()
    {
        string scene = (Go2Importer.Arg("-sensorScene") ?? "Mirror") == "Sim" ? Go2Sim.SimScenePath : Go2Mirror.MirrorScenePath;
        float secs = float.TryParse(Go2Importer.Arg("-sensorSeconds"), NumberStyles.Float, CultureInfo.InvariantCulture, out var s) ? s : 20f;
        Go2SensorsPlay.Begin(scene, secs);
    }
}

// Teste em Play. Sobrevive ao domain reload da entrada em Play via SessionState.
[InitializeOnLoad]
static class Go2SensorsPlay
{
    const string KeyActive = "Go2SensorsPlay.active";
    const string KeySeconds = "Go2SensorsPlay.seconds";
    const string KeyRequested = "Go2SensorsPlay.requested";
    const string Tag = Go2Sensors.Tag;
    const float Warmup = 3f;

    static double s_PlayStart = -1, s_MeasureStart = -1;
    static int s_Cam0, s_Lidar0;

    static Go2SensorsPlay()
    {
        if (SessionState.GetBool(KeyActive, false)) EditorApplication.update += Tick;
    }

    public static void Begin(string scenePath, float seconds)
    {
        try
        {
            EditorSceneManager.OpenScene(scenePath, OpenSceneMode.Single);
            SessionState.SetBool(KeyActive, true);
            SessionState.SetFloat(KeySeconds, seconds);
            SessionState.SetFloat(KeyRequested, (float)EditorApplication.timeSinceStartup);
            EditorApplication.update += Tick;
            Debug.Log($"{Tag} Entrando em Play em {scenePath} por {seconds:F0} s");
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
            if (now - SessionState.GetFloat(KeyRequested, (float)now) > 120) Finish("não entrou em Play em 120 s", null, null);
            return;
        }
        if (s_PlayStart < 0)
        {
            s_PlayStart = now;
            Application.targetFrameRate = 60;
            Debug.Log($"{Tag} Em Play (gráficos: {SystemInfo.graphicsDeviceType})");
            return;
        }
        var cam = UnityEngine.Object.FindObjectOfType<RgbdCameraPublisher>();
        var lidar = UnityEngine.Object.FindObjectOfType<LidarScanPublisher>();
        double t = now - s_PlayStart;
        if (t < Warmup) return;
        if (s_MeasureStart < 0)
        {
            s_MeasureStart = now;
            s_Cam0 = cam != null ? cam.Published : 0;
            s_Lidar0 = lidar != null ? lidar.Published : 0;
            return;
        }
        if (t >= Warmup + SessionState.GetFloat(KeySeconds, 20f)) Finish(null, cam, lidar);
    }

    static void Finish(string error, RgbdCameraPublisher cam, LidarScanPublisher lidar)
    {
        EditorApplication.update -= Tick;
        SessionState.EraseBool(KeyActive);
        var fails = new List<string>();
        if (error != null) fails.Add(error);
        else
        {
            double dt = EditorApplication.timeSinceStartup - s_MeasureStart;
            if (cam == null) fails.Add("RgbdCameraPublisher não encontrado");
            if (lidar == null) fails.Add("LidarScanPublisher não encontrado");
            if (cam != null)
            {
                float hz = (float)((cam.Published - s_Cam0) / dt);
                Debug.Log($"{Tag} Câmera: {cam.Published - s_Cam0} pares cor+profundidade em {dt:F1} s = {hz:F2} Hz");
                if (hz < 9f || hz > 11f) fails.Add($"câmera a {hz:F2} Hz (esperado ~10)");
                if (cam.LastColor == null || cam.LastColor.Length != Go2Sensors.Width * Go2Sensors.Height * 3) fails.Add("imagem de cor com tamanho errado");
                if (cam.LastDepth == null || cam.LastDepth.Length != Go2Sensors.Width * Go2Sensors.Height) fails.Add("profundidade com tamanho errado");
                else
                {
                    var valid = cam.LastDepth.Where(d => d > 0f).ToArray();
                    Debug.Log(string.Format(CultureInfo.InvariantCulture, "{0} Profundidade: {1} de {2} pixels com retorno, mín={3:F3} máx={4:F3} m, centro={5:F3} m, linha de baixo (centro)={6:F3} m",
                        Tag, valid.Length, cam.LastDepth.Length, valid.DefaultIfEmpty(0).Min(), valid.DefaultIfEmpty(0).Max(),
                        cam.LastDepth[Go2Sensors.Height / 2 * Go2Sensors.Width + Go2Sensors.Width / 2],
                        cam.LastDepth[(Go2Sensors.Height - 1) * Go2Sensors.Width + Go2Sensors.Width / 2]));
                    if (valid.Length == 0 || valid.Max() > 10.01f) fails.Add("profundidade sem retorno ou acima do far");
                    SavePngs(cam);
                }
            }
            if (lidar != null)
            {
                float hz = (float)((lidar.Published - s_Lidar0) / dt);
                var r = lidar.LastScan?.ranges;
                int finite = r?.Count(x => !float.IsInfinity(x)) ?? 0;
                Debug.Log(string.Format(CultureInfo.InvariantCulture, "{0} LIDAR: {1} varreduras em {2:F1} s = {3:F2} Hz; {4} ranges, {5} com retorno (mín={6:F3} m); " +
                    "ângulos {7:F4}..{8:F4} rad passo {9:F5}; frente (0°)={10:F3} m",
                    Tag, lidar.Published - s_Lidar0, dt, hz, r?.Length ?? 0, finite,
                    finite > 0 ? r.Where(x => !float.IsInfinity(x)).Min() : float.NaN,
                    lidar.LastScan?.angle_min, lidar.LastScan?.angle_max, lidar.LastScan?.angle_increment, r != null ? r[r.Length / 2] : float.NaN));
                if (hz < 9f || hz > 11f) fails.Add($"LIDAR a {hz:F2} Hz (esperado ~10)");
                if (r == null || r.Length != Go2Sensors.Rays) fails.Add($"LIDAR com {r?.Length ?? 0} ranges");
                if (finite == 0) fails.Add("LIDAR sem nenhum retorno (pilares?)");
            }
        }
        if (fails.Count > 0)
        {
            Debug.LogError($"{Tag} TESTE FALHOU: {string.Join("; ", fails)}");
            EditorApplication.Exit(1);
        }
        else
        {
            Debug.Log($"{Tag} TESTE OK");
            EditorApplication.Exit(0);
        }
    }

    // Salva a última cor e a última profundidade (cinza: perto = claro, 0 = sem retorno = preto).
    static void SavePngs(RgbdCameraPublisher cam)
    {
        int w = Go2Sensors.Width, h = Go2Sensors.Height;
        var rgb = new Texture2D(w, h, TextureFormat.RGB24, false);
        var gray = new Texture2D(w, h, TextureFormat.RGB24, false);
        var c = new Color32[w * h];
        var g = new Color32[w * h];
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                int src = y * w + x, dst = (h - 1 - y) * w + x; // Texture2D começa embaixo
                c[dst] = new Color32(cam.LastColor[3 * src], cam.LastColor[3 * src + 1], cam.LastColor[3 * src + 2], 255);
                float d = cam.LastDepth[src];
                byte v = d > 0f ? (byte)Mathf.RoundToInt(255f * (1f - Mathf.Clamp01(d / 8f))) : (byte)0;
                g[dst] = new Color32(v, v, v, 255);
            }
        rgb.SetPixels32(c); rgb.Apply();
        gray.SetPixels32(g); gray.Apply();
        string dir = Go2Sim.RepoPath("docs/img");
        Directory.CreateDirectory(dir);
        File.WriteAllBytes(Path.Combine(dir, "sensor_rgb.png"), rgb.EncodeToPNG());
        File.WriteAllBytes(Path.Combine(dir, "sensor_depth.png"), gray.EncodeToPNG());
        UnityEngine.Object.DestroyImmediate(rgb);
        UnityEngine.Object.DestroyImmediate(gray);
        Debug.Log($"{Tag} Imagens salvas em {dir}/sensor_rgb.png e sensor_depth.png");
    }
}
