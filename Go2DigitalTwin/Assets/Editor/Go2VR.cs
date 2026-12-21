// Modo VR (OpenXR + XR Interaction Toolkit) em modo batch: configura o XR, monta e verifica a cena VR
// e roda o teste em Play com o XR Device Simulator.
//
//   unity run <projeto> -- -nographics -executeMethod Go2VR.BuildVRBatch
//   unity run <projeto> -- -nographics -executeMethod Go2VR.VerifyVRBatch
//   ~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -projectPath <projeto> -logFile - \
//       -executeMethod Go2VR.PlayTestBatch      (com scripts/run_sim.sh -- --gait teleop rodando)
//
// BuildVR: liga o loader OpenXR para Standalone (XR Plug-in Management) com os perfis de controle
// Oculus Touch e Khronos Simple, abre a cena Sim (Assets/Scenes/Sim.unity, que precisa existir:
// Go2Sim.BuildSimBatch) e, sem salvá-la, troca a câmera que segue o robô por um XR Origin preso ao
// link "base" na posição da câmera frontal (vista egocêntrica). A câmera do operador só gira com a
// cabeça (TrackedPoseDriver RotationOnly): a posição é a do robô. Acrescenta o XR Device Simulator
// (amostra do XRIT copiada em Assets/Samples/), salvo desligado e ligado no Play pelo
// Go2XRSimulatorGate só se não houver headset, e o Go2Teleop (/cmd_vel e /go2/sit), e salva
// Assets/Scenes/VR.unity.
//
// PlayTestBatch: entra em Play (com GPU), cria um teclado e um mouse virtuais e aperta as teclas do
// XR Device Simulator: Left Shift + W (stick do controle esquerdo para a frente) por 8 s, Left Shift
// + B (botão primário: deitar), de novo (levantar), e botão direito do mouse + arrasto (girar a
// cabeça). Confere o que o Go2Teleop publicou, o deslocamento e a altura do robô na Unity e salva a
// vista egocêntrica em docs/img/vr_ego.png e docs/img/vr_ego_head.png.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Unity.Robotics.ROSTCPConnector;
using Unity.XR.CoreUtils;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEditor.XR.Management;
using UnityEditor.XR.Management.Metadata;
using UnityEditor.XR.OpenXR.Features;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.LowLevel;
using UnityEngine.InputSystem.XR;
using UnityEngine.SceneManagement;
using UnityEngine.XR.Interaction.Toolkit.Inputs.Simulation;
using UnityEngine.XR.Management;
using UnityEngine.XR.OpenXR;
using UnityEngine.XR.OpenXR.Features.Interactions;

public static class Go2VR
{
    internal const string VRScenePath = "Assets/Scenes/VR.unity";
    internal const string SimulatorPrefabPath =
        "Assets/Samples/XR Interaction Toolkit/3.0.10/XR Device Simulator/XR Device Simulator.prefab";
    const string XRSettingsPath = "Assets/XR/XRGeneralSettingsPerBuildTarget.asset";
    const string OpenXRLoaderType = "UnityEngine.XR.OpenXR.OpenXRLoader";
    internal const string Tag = "[Go2VR]";
    // Câmera frontal do Go2 (mesma montagem da câmera RGB-D), ROS (0,33; 0; 0,045) no link base.
    static readonly Vector3 HeadPosRos = new Vector3(0.33f, 0f, 0.045f);
    static Vector3 RosToUnity(Vector3 p) => new Vector3(-p.y, p.z, p.x);

    // ---- XR Plug-in Management / OpenXR ----

    public static void ConfigureXR()
    {
        var bt = BuildTargetGroup.Standalone;
        EditorBuildSettings.TryGetConfigObject(XRGeneralSettings.k_SettingsKey, out XRGeneralSettingsPerBuildTarget perTarget);
        if (perTarget == null)
        {
            perTarget = AssetDatabase.LoadAssetAtPath<XRGeneralSettingsPerBuildTarget>(XRSettingsPath);
            if (perTarget == null)
            {
                Directory.CreateDirectory(Path.GetDirectoryName(XRSettingsPath));
                perTarget = ScriptableObject.CreateInstance<XRGeneralSettingsPerBuildTarget>();
                AssetDatabase.CreateAsset(perTarget, XRSettingsPath);
            }
            EditorBuildSettings.AddConfigObject(XRGeneralSettings.k_SettingsKey, perTarget, true);
        }
        if (!perTarget.HasSettingsForBuildTarget(bt)) perTarget.CreateDefaultSettingsForBuildTarget(bt);
        if (!perTarget.HasManagerSettingsForBuildTarget(bt)) perTarget.CreateDefaultManagerSettingsForBuildTarget(bt);
        var general = perTarget.SettingsForBuildTarget(bt);
        general.InitManagerOnStart = true; // com um runtime OpenXR (headset), o XR liga sozinho no Play
        var manager = general.Manager;
        if (!manager.activeLoaders.Any(l => l is OpenXRLoader) &&
            !XRPackageMetadataStore.AssignLoader(manager, OpenXRLoaderType, bt))
            throw new Exception($"{Tag} Não consegui ligar o loader OpenXR para {bt}");
        EditorUtility.SetDirty(general);
        EditorUtility.SetDirty(manager);

        FeatureHelpers.RefreshFeatures(bt);
        var oxr = OpenXRSettings.GetSettingsForBuildTargetGroup(bt);
        if (oxr == null) throw new Exception($"{Tag} OpenXRSettings para {bt} não encontrado");
        foreach (var f in new UnityEngine.XR.OpenXR.Features.OpenXRFeature[]
                     { oxr.GetFeature<OculusTouchControllerProfile>(), oxr.GetFeature<KHRSimpleControllerProfile>() })
        {
            if (f == null) throw new Exception($"{Tag} Perfil de controle OpenXR ausente");
            f.enabled = true;
            EditorUtility.SetDirty(f);
        }
        EditorUtility.SetDirty(oxr);
        AssetDatabase.SaveAssets();
        Debug.Log($"{Tag} XR: loaders Standalone = {string.Join(", ", manager.activeLoaders.Select(l => l.GetType().Name))}; " +
                  $"perfis OpenXR = {string.Join(", ", oxr.GetFeatures().Where(f => f.enabled && f is UnityEngine.XR.OpenXR.Features.OpenXRInteractionFeature).Select(f => f.GetType().Name))}");
    }

    // ---- Cena VR ----

    [MenuItem("Go2/Montar cena VR")]
    public static void BuildVR()
    {
        ConfigureXR();
        if (!File.Exists(Go2Sim.SimScenePath))
            throw new Exception($"{Tag} {Go2Sim.SimScenePath} não existe: rode Go2Sim.BuildSimBatch antes");
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(SimulatorPrefabPath);
        if (prefab == null || prefab.GetComponent<XRDeviceSimulator>() == null)
            throw new Exception($"{Tag} Prefab do XR Device Simulator não encontrado em {SimulatorPrefabPath}");

        var scene = EditorSceneManager.OpenScene(Go2Sim.SimScenePath, OpenSceneMode.Single);
        var all = scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)).ToArray();
        var sc = all.Select(t => t.GetComponent<SimController>()).FirstOrDefault(c => c != null);
        if (sc == null || sc.rootBody == null) throw new Exception($"{Tag} SimController não encontrado na cena Sim");
        var baseAB = sc.rootBody;

        // A câmera de terceira pessoa da cena Sim sai: na VR a câmera principal é a do operador.
        foreach (var follow in all.Select(t => t.GetComponent<MirrorCameraFollow>()).Where(f => f != null).ToArray())
            UnityEngine.Object.DestroyImmediate(follow.gameObject);
        foreach (var c in all.Select(t => t != null ? t.GetComponent<Camera>() : null).Where(c => c != null && c.CompareTag("MainCamera")).ToArray())
            UnityEngine.Object.DestroyImmediate(c.gameObject);

        var originGo = new GameObject("XR Origin (Go2)");
        originGo.transform.SetParent(baseAB.transform, false);
        originGo.transform.localPosition = RosToUnity(HeadPosRos);
        originGo.transform.localRotation = Quaternion.identity;
        var offsetGo = new GameObject("Camera Offset");
        offsetGo.transform.SetParent(originGo.transform, false);
        var camGo = new GameObject("Main Camera") { tag = "MainCamera" };
        camGo.transform.SetParent(offsetGo.transform, false);
        var cam = camGo.AddComponent<Camera>();
        cam.nearClipPlane = 0.1f; // a carcaça da cabeça fica a menos de 0,1 m da câmera
        cam.farClipPlane = 100f;
        cam.fieldOfView = 60f;
        camGo.AddComponent<AudioListener>();
        var tpd = camGo.AddComponent<TrackedPoseDriver>();
        tpd.trackingType = TrackedPoseDriver.TrackingType.RotationOnly;
        tpd.updateType = TrackedPoseDriver.UpdateType.UpdateAndBeforeRender;
        tpd.positionInput = new InputActionProperty(new InputAction("Head Position", binding: "<XRHMD>/centerEyePosition", expectedControlType: "Vector3"));
        tpd.rotationInput = new InputActionProperty(new InputAction("Head Rotation", binding: "<XRHMD>/centerEyeRotation", expectedControlType: "Quaternion"));
        tpd.trackingStateInput = new InputActionProperty(new InputAction("Head Tracking State", binding: "<XRHMD>/trackingState", expectedControlType: "Integer"));
        var origin = originGo.AddComponent<XROrigin>();
        origin.Origin = originGo;
        origin.CameraFloorOffsetObject = offsetGo;
        origin.Camera = cam;
        origin.RequestedTrackingOriginMode = XROrigin.TrackingOriginMode.Device;
        origin.CameraYOffset = 0f; // a altura é a da cabeça do robô, não a do operador

        var simGo = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
        simGo.name = "XR Device Simulator";
        simGo.GetComponent<XRDeviceSimulator>().cameraTransform = camGo.transform;
        simGo.SetActive(false); // o Go2XRSimulatorGate liga no Play se não houver headset

        var vrGo = new GameObject("VR");
        SceneManager.MoveGameObjectToScene(vrGo, scene);
        vrGo.AddComponent<Go2XRSimulatorGate>().deviceSimulator = simGo;
        vrGo.AddComponent<Go2Teleop>();

        if (!EditorSceneManager.SaveScene(scene, VRScenePath))
            throw new Exception($"{Tag} Falha ao salvar {VRScenePath}");
        if (!EditorBuildSettings.scenes.Any(s => s.path == VRScenePath))
            EditorBuildSettings.scenes = EditorBuildSettings.scenes
                .Append(new EditorBuildSettingsScene(VRScenePath, true)).ToArray();
        AssetDatabase.SaveAssets();
        Debug.Log($"{Tag} XR Origin em base{RosToUnity(HeadPosRos):F3}; cena salva em {VRScenePath}; Build Settings: " +
                  string.Join(", ", EditorBuildSettings.scenes.Select(s => s.path)));
    }

    // Confere o XR, os pacotes e a cena VR. Lança exceção se algo estiver errado.
    public static void VerifyVR()
    {
        var problems = new List<string>();
        void Check(bool ok, string msg) { if (!ok) problems.Add(msg); }

        string manifest = File.ReadAllText(Go2Sim.RepoPath("Go2DigitalTwin/Packages/manifest.json"));
        Check(manifest.Contains("\"com.unity.xr.openxr\""), "com.unity.xr.openxr fora do manifest.json");
        Check(manifest.Contains("\"com.unity.xr.interaction.toolkit\""), "com.unity.xr.interaction.toolkit fora do manifest.json");
#if !(ENABLE_INPUT_SYSTEM && ENABLE_LEGACY_INPUT_MANAGER)
        problems.Add("Active Input Handling precisa ser Both (Input System para o XR, legado para o resto)");
#endif
#if !ROS2
        problems.Add("scripts compilados sem o define ROS2");
#endif
        var general = XRGeneralSettingsPerBuildTarget.XRGeneralSettingsForBuildTarget(BuildTargetGroup.Standalone);
        var loaders = general?.Manager?.activeLoaders?.Select(l => l.GetType().Name).ToArray() ?? new string[0];
        Check(loaders.Contains(nameof(OpenXRLoader)), $"loader OpenXR desligado para Standalone (loaders: {string.Join(",", loaders)})");
        var oxr = OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Standalone);
        var profiles = oxr?.GetFeatures().Where(f => f.enabled && f is UnityEngine.XR.OpenXR.Features.OpenXRInteractionFeature)
            .Select(f => f.GetType().Name).ToArray() ?? new string[0];
        Check(profiles.Contains(nameof(OculusTouchControllerProfile)), "perfil Oculus Touch desligado");
        Debug.Log($"{Tag} XR: loaders={string.Join(",", loaders)} perfis={string.Join(",", profiles)} initOnStart={general?.InitManagerOnStart}");

        Check(File.Exists(VRScenePath), $"cena {VRScenePath} não existe");
        if (!File.Exists(VRScenePath)) throw new Exception($"{Tag} {string.Join("; ", problems)}");
        var scene = EditorSceneManager.OpenScene(VRScenePath, OpenSceneMode.Single);
        var all = scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)).ToArray();
        int missing = all.Sum(t => GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject));
        Check(missing == 0, $"{missing} scripts ausentes");
        T[] Find<T>() where T : Component => all.Select(t => t.GetComponent<T>()).Where(c => c != null).ToArray();

        var scs = Find<SimController>();
        Check(scs.Length == 1 && scs[0].simMode && scs[0].rootBody != null && scs[0].rootBody.name == "base" && !scs[0].rootBody.immovable,
              "SimController (modo Sim, raiz 'base' móvel) ausente");
        Check(Find<MirrorCameraFollow>().Length == 0, "câmera de terceira pessoa (MirrorCameraFollow) ainda na cena");
        var mains = Find<Camera>().Where(c => c.enabled && c.CompareTag("MainCamera")).ToArray();
        Check(mains.Length == 1, $"{mains.Length} câmeras principais ativas (esperado 1)");
        var origins = Find<XROrigin>();
        Check(origins.Length == 1, $"{origins.Length} XR Origin (esperado 1)");
        var origin = origins.FirstOrDefault();
        if (origin != null)
        {
            Check(origin.transform.parent != null && origin.transform.parent.name == "base", "XR Origin fora do link base");
            Check((origin.transform.localPosition - RosToUnity(HeadPosRos)).sqrMagnitude < 1e-6f, $"XR Origin em {origin.transform.localPosition:F3}");
            Check(origin.Camera != null && mains.Contains(origin.Camera), "câmera do XR Origin não é a principal");
            Check(Mathf.Approximately(origin.CameraYOffset, 0f), $"CameraYOffset {origin.CameraYOffset} (esperado 0)");
            var tpd = origin.Camera != null ? origin.Camera.GetComponent<TrackedPoseDriver>() : null;
            Check(tpd != null && tpd.trackingType == TrackedPoseDriver.TrackingType.RotationOnly, "câmera sem TrackedPoseDriver RotationOnly");
            Check(tpd != null && tpd.rotationInput.action != null && tpd.rotationInput.action.bindings.Any(b => b.path == "<XRHMD>/centerEyeRotation"),
                  "TrackedPoseDriver sem a rotação do <XRHMD>");
            Debug.Log($"{Tag} XR Origin: base{origin.transform.localPosition:F3} câmera near/far={origin.Camera?.nearClipPlane}/{origin.Camera?.farClipPlane} " +
                      $"fov={origin.Camera?.fieldOfView} tracking={tpd?.trackingType}");
        }
        var sims = Find<XRDeviceSimulator>();
        Check(sims.Length == 1, $"{sims.Length} XR Device Simulator (esperado 1)");
        var gates = Find<Go2XRSimulatorGate>();
        Check(gates.Length == 1 && sims.Length == 1 && gates[0].deviceSimulator == sims[0].gameObject && !sims[0].gameObject.activeSelf,
              "XR Device Simulator precisa ficar desligado na cena e ligado pelo Go2XRSimulatorGate");
        var teleops = Find<Go2Teleop>();
        Check(teleops.Length == 1, $"{teleops.Length} Go2Teleop (esperado 1)");
        var tel = teleops.FirstOrDefault();
        if (tel != null)
        {
            Check(tel.cmdVelTopic == "/cmd_vel" && tel.sitTopic == "/go2/sit", $"tópicos {tel.cmdVelTopic} {tel.sitTopic}");
            Check(tel.maxLinear > 0f && tel.maxLinear <= 1f && tel.maxAngular > 0f && tel.maxAngular <= 2f, "limites de velocidade");
            Check(tel.publishRate >= 10f, $"publishRate {tel.publishRate}");
            Debug.Log($"{Tag} Go2Teleop: {tel.cmdVelTopic} (máx {tel.maxLinear} m/s, {tel.maxAngular} rad/s, zona morta {tel.deadzone}, {tel.publishRate} Hz) " +
                      $"{tel.sitTopic}; stick {Go2Teleop.MoveBinding}");
        }
        Go2Sensors.Check(all, problems);
        var conns = Find<ROSConnection>();
        Check(conns.Length == 1 && conns[0].RosIPAddress == "127.0.0.1" && conns[0].RosPort == 10000, "ROSConnection 127.0.0.1:10000");
        Check(EditorBuildSettings.scenes.Any(s => s.path == VRScenePath && s.enabled), "VR fora do Build Settings");

        if (problems.Count > 0)
            throw new Exception($"{Tag} Cena VR com problemas: {string.Join("; ", problems)}");
        Debug.Log($"{Tag} Verificação VR OK");
    }

    // ---- Pontos de entrada para -executeMethod ----

    public static void BuildVRBatch() => Go2Importer.Run(BuildVR);

    public static void VerifyVRBatch() => Go2Importer.Run(VerifyVR);

    public static void PlayTestBatch() => Go2VRPlay.Begin();
}

// Teste em Play com o XR Device Simulator. Sobrevive ao domain reload da entrada em Play via SessionState.
[InitializeOnLoad]
static class Go2VRPlay
{
    const string KeyActive = "Go2VRPlay.active";
    const string KeyRequested = "Go2VRPlay.requested";
    const string Tag = Go2VR.Tag;

    // Fases (s desde a entrada em Play).
    const float WalkStart = 6f, WalkEnd = 14f, SitAt = 15f, StandAt = 20f, HeadStart = 24f, HeadEnd = 25f, End = 27f;

    static double s_PlayStart = -1;
    static Keyboard s_Kb;
    static Mouse s_Mouse;
    static Vector3 s_P0, s_P1, s_Fwd0;
    static int s_LastLogSecond = -1;
    static float s_Z0 = float.NaN, s_ZSitMin = float.MaxValue, s_ZStand = float.NaN, s_Yaw0 = float.NaN, s_Yaw1 = float.NaN;
    static int s_Cmd0, s_MouseFrame = -1, s_MouseDrags;
    const int MouseDrags = 15;
    static bool s_SatSeen, s_Shot1;
    static string s_LastPhase = "";

    static Go2VRPlay()
    {
        if (SessionState.GetBool(KeyActive, false)) EditorApplication.update += Tick;
    }

    public static void Begin()
    {
        try
        {
            EditorSceneManager.OpenScene(Go2VR.VRScenePath, OpenSceneMode.Single);
            SessionState.SetBool(KeyActive, true);
            SessionState.SetFloat(KeyRequested, (float)EditorApplication.timeSinceStartup);
            EditorApplication.update += Tick;
            Debug.Log($"{Tag} Entrando em Play em {Go2VR.VRScenePath}");
            EditorApplication.isPlaying = true;
        }
        catch (Exception e)
        {
            Debug.LogError($"{Tag} FALHA: {e}");
            EditorApplication.Exit(1);
        }
    }

    static void Keys(params Key[] keys)
    {
        if (s_Kb != null) InputSystem.QueueStateEvent(s_Kb, new KeyboardState(keys));
    }

    static void Phase(string name)
    {
        if (name == s_LastPhase) return;
        s_LastPhase = name;
        Debug.Log($"{Tag} [{EditorApplication.timeSinceStartup - s_PlayStart:F1} s] {name}");
    }

    static float Yaw(Camera cam) => cam.transform.localEulerAngles.y > 180f ? cam.transform.localEulerAngles.y - 360f : cam.transform.localEulerAngles.y;

    static void Tick()
    {
        double now = EditorApplication.timeSinceStartup;
        if (!EditorApplication.isPlaying)
        {
            if (now - SessionState.GetFloat(KeyRequested, (float)now) > 180) Finish("não entrou em Play em 180 s", null, null);
            return;
        }
        if (s_PlayStart < 0)
        {
            s_PlayStart = now;
            Application.targetFrameRate = 60;
            // Em batch a janela nunca tem foco: o Input System precisa aceitar entrada assim mesmo.
            InputSystem.settings.backgroundBehavior = InputSettings.BackgroundBehavior.IgnoreFocus;
            InputSystem.settings.editorInputBehaviorInPlayMode = InputSettings.EditorInputBehaviorInPlayMode.AllDeviceInputAlwaysGoesToGameView;
            s_Kb = InputSystem.AddDevice<Keyboard>("Go2TestKeyboard");
            s_Mouse = InputSystem.AddDevice<Mouse>("Go2TestMouse");
            Debug.Log($"{Tag} Em Play (gráficos: {SystemInfo.graphicsDeviceType}); XR ativo: " +
                      $"{UnityEngine.XR.Management.XRGeneralSettings.Instance?.Manager?.activeLoader?.name ?? "nenhum (sem runtime OpenXR)"}");
            return;
        }
        if (UnityEngine.Object.FindObjectOfType<XRDeviceSimulator>() == null) { Finish("XR Device Simulator não ligou no Play", null, null); return; }
        var tel = UnityEngine.Object.FindObjectOfType<Go2Teleop>();
        var sc = UnityEngine.Object.FindObjectOfType<SimController>();
        var cam = Camera.main;
        if (tel == null || sc == null || cam == null) { Finish("Go2Teleop, SimController ou Camera.main ausente", tel, sc); return; }
        var body = sc.rootBody.transform;
        float t = (float)(now - s_PlayStart);
        if ((int)t != s_LastLogSecond)
        {
            s_LastLogSecond = (int)t;
            Debug.Log(string.Format(CultureInfo.InvariantCulture, "{0} t={1} s base=({2:F2}, {3:F3}, {4:F2}) yaw={5:F0}° cmd=({6:F2}, {7:F2}) sit={8}",
                Tag, s_LastLogSecond, body.position.x, body.position.y, body.position.z, body.eulerAngles.y, tel.LastLinear, tel.LastAngular, tel.Sit));
        }

        if (t < WalkStart)
        {
            Phase("parado (robô em pé)");
            s_P0 = body.position;
            s_Fwd0 = body.forward; // ROS x do robô no início do stick
            s_Z0 = body.position.y;
            s_Cmd0 = tel.CmdPublished;
        }
        else if (t < WalkEnd)
        {
            Phase("Left Shift + W: stick esquerdo para a frente");
            Keys(Key.LeftShift, Key.W);
            if (!s_Shot1 && t > WalkStart + 4f) { s_Shot1 = true; Capture(cam, "vr_ego.png"); }
        }
        else if (t < SitAt)
        {
            Phase("soltou o stick");
            Keys();
            s_P1 = body.position;
        }
        else if (t < StandAt)
        {
            Phase("Left Shift + B: deitar");
            Keys(t < SitAt + 0.3f ? new[] { Key.LeftShift, Key.B } : new[] { Key.LeftShift });
            if (tel.Sit) s_SatSeen = true;
            s_ZSitMin = Mathf.Min(s_ZSitMin, body.position.y);
        }
        else if (t < HeadStart)
        {
            Phase("Left Shift + B: levantar");
            Keys(t < StandAt + 0.3f ? new[] { Key.LeftShift, Key.B } : new Key[0]);
            s_ZStand = body.position.y;
            if (float.IsNaN(s_Yaw0) && t > HeadStart - 0.5f) s_Yaw0 = Yaw(cam);
        }
        else if (t < HeadEnd)
        {
            Phase("botão direito do mouse + arrasto: girar a cabeça");
            // Um arrasto por quadro renderizado, num número fixo de quadros (o update do editor roda
            // mais vezes que o quadro do Play, e cada evento soma no giro).
            if (s_Mouse != null && Time.frameCount != s_MouseFrame && s_MouseDrags < MouseDrags)
            {
                s_MouseFrame = Time.frameCount;
                s_MouseDrags++;
                InputSystem.QueueStateEvent(s_Mouse, new MouseState { delta = new Vector2(4f, 0f) }.WithButton(MouseButton.Right));
            }
        }
        else if (t < End)
        {
            Phase("soltou o mouse");
            if (s_Mouse != null) InputSystem.QueueStateEvent(s_Mouse, new MouseState());
            if (float.IsNaN(s_Yaw1) && t > HeadEnd + 1f) { s_Yaw1 = Yaw(cam); Capture(cam, "vr_ego_head.png"); }
        }
        else Finish(null, tel, sc);
    }

    static void Finish(string error, Go2Teleop tel, SimController sc)
    {
        EditorApplication.update -= Tick;
        SessionState.EraseBool(KeyActive);
        var fails = new List<string>();
        if (error != null) fails.Add(error);
        else
        {
            var fwd = s_Fwd0;
            fwd.y = 0f;
            float adv = Vector3.Dot(s_P1 - s_P0, fwd.normalized);
            float cmds = tel.CmdPublished - s_Cmd0;
            Debug.Log(string.Format(CultureInfo.InvariantCulture,
                "{0} Teleop: {1} /cmd_vel publicados ({2:F1} Hz), maior linear.x = {3:F3} m/s, {4} /go2/sit; deitou={5} sit final={6}",
                Tag, cmds, cmds / (End - WalkStart), tel.MaxLinearSent, tel.SitPublished, s_SatSeen, tel.Sit));
            Debug.Log(string.Format(CultureInfo.InvariantCulture,
                "{0} Robô na Unity: avançou {1:F3} m em {2:F0} s de stick (de ({3:F2},{4:F2}) para ({5:F2},{6:F2})); altura em pé {7:F3} m, " +
                "mínima deitado {8:F3} m, depois de levantar {9:F3} m",
                Tag, adv, WalkEnd - WalkStart, s_P0.x, s_P0.z, s_P1.x, s_P1.z, s_Z0, s_ZSitMin, s_ZStand));
            Debug.Log(string.Format(CultureInfo.InvariantCulture, "{0} Cabeça: yaw da câmera {1:F1}° -> {2:F1}°", Tag, s_Yaw0, s_Yaw1));
            if (Mathf.Abs(tel.MaxLinearSent - tel.maxLinear) > 0.02f) fails.Add($"linear.x máximo {tel.MaxLinearSent:F3} (esperado {tel.maxLinear})");
            if (cmds / (End - WalkStart) < 15f) fails.Add("/cmd_vel abaixo de 15 Hz");
            if (!s_SatSeen || tel.Sit) fails.Add("botão primário não alternou deitar/levantar");
            if (adv < 0.3f) fails.Add($"robô avançou só {adv:F3} m");
            if (!(s_Z0 - s_ZSitMin > 0.1f)) fails.Add($"robô não deitou (altura {s_Z0:F3} -> {s_ZSitMin:F3})");
            if (!(s_ZStand - s_ZSitMin > 0.1f)) fails.Add($"robô não levantou (altura {s_ZSitMin:F3} -> {s_ZStand:F3})");
            if (!(Mathf.Abs(Mathf.DeltaAngle(s_Yaw0, s_Yaw1)) > 5f)) fails.Add("a vista não girou com a cabeça simulada");
        }
        if (s_Kb != null) InputSystem.RemoveDevice(s_Kb);
        if (s_Mouse != null) InputSystem.RemoveDevice(s_Mouse);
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

    // Renderiza a câmera do operador (vista egocêntrica) num PNG em docs/img.
    static void Capture(Camera cam, string file)
    {
        const int w = 960, h = 540;
        var rt = new RenderTexture(w, h, 24);
        var prev = cam.targetTexture;
        cam.targetTexture = rt;
        cam.Render();
        cam.targetTexture = prev;
        var active = RenderTexture.active;
        RenderTexture.active = rt;
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
        tex.Apply();
        RenderTexture.active = active;
        string dir = Go2Sim.RepoPath("docs/img");
        Directory.CreateDirectory(dir);
        File.WriteAllBytes(Path.Combine(dir, file), tex.EncodeToPNG());
        UnityEngine.Object.DestroyImmediate(tex);
        rt.Release();
        UnityEngine.Object.DestroyImmediate(rt);
        Debug.Log($"{Tag} Vista egocêntrica salva em docs/img/{file}");
    }
}
