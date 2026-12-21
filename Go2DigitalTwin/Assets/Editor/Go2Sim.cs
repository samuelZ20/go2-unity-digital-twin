// Modo Sim em modo batch: monta e verifica a cena Sim, roda o teste de degrau e o teste de trote.
//
//   unity run <projeto> -- -nographics -executeMethod Go2Sim.BuildSimBatch
//   unity run <projeto> -- -nographics -executeMethod Go2Sim.VerifySimBatch
//   Unity -batchmode -nographics -projectPath <projeto> -logFile - -executeMethod Go2Sim.StepTestBatch
//   Unity -batchmode -nographics -projectPath <projeto> -logFile - -executeMethod Go2Sim.PlayTestBatch \
//         -simSeconds 30     (com scripts/run_sim.sh rodando)
//
// Os dois testes em Play chamam o editor direto (sem "unity run"), porque o "unity run" acrescenta
// -quit, que fecha a Unity antes de o Play começar (mesmo caso do Go2Mirror.PlayTestBatch).
//
// BuildSimBatch: abre a Go2Twin (robô importado), deixa a raiz móvel, acrescenta o ROSConnection,
// o SimController, a câmera que segue o robô e os PhysicMaterial (Assets/Physics/, gerados do
// go2_physics.json) no chão e nos colisores do robô, e salva Assets/Scenes/Sim.unity. A cena não
// tem MirrorController: o modo Mirror fica na Mirror.unity.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.UrdfImporter;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Go2Sim
{
    internal const string SimScenePath = "Assets/Scenes/Sim.unity";
    const string PrefabPath = "Assets/Resources/ROSConnectionPrefab.prefab";
    const string MaterialDir = "Assets/Physics";
    internal const string Tag = "[Go2Sim]";

    internal static string RepoPath(string rel) => Path.GetFullPath(Path.Combine(Application.dataPath, "../..", rel));
    static string ConfigPath => Path.Combine(Application.dataPath, "StreamingAssets", SimPhysicsConfig.FileName);

    // ---- Cena Sim ----

    [MenuItem("Go2/Montar cena Sim")]
    public static void BuildSim()
    {
        Go2Mirror.SetupRos();
        var cfg = SimPhysicsConfig.Load(ConfigPath);

        var scene = EditorSceneManager.OpenScene(Go2Importer.ScenePath, OpenSceneMode.Single);
        var robot = scene.GetRootGameObjects().FirstOrDefault(g => g.GetComponent<UrdfRobot>() != null);
        if (robot == null) throw new Exception($"{Tag} Robô (UrdfRobot) não encontrado em {Go2Importer.ScenePath}");
        var baseAB = robot.GetComponentsInChildren<ArticulationBody>(true).FirstOrDefault(a => a.isRoot);
        if (baseAB == null || baseAB.name != "base")
            throw new Exception($"{Tag} ArticulationBody raiz 'base' não encontrado");
        baseAB.immovable = false;

        var ctrl = robot.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
        if (ctrl != null) ctrl.enabled = false;

        var ground = scene.GetRootGameObjects().FirstOrDefault(g => g.name == "Ground")?.GetComponent<Collider>();
        if (ground == null) throw new Exception($"{Tag} Chão 'Ground' com colisor não encontrado");

        // PhysicMaterial como assets (o SimController reaplica os valores do JSON no Awake).
        Directory.CreateDirectory(MaterialDir);
        var foot = SaveMaterial("Go2Foot", cfg.foot_material);
        var rob = SaveMaterial("Go2Robot", cfg.robot_material);
        var floor = SaveMaterial("Ground", cfg.floor_material);
        ground.sharedMaterial = floor;
        int nFoot = 0;
        foreach (var c in robot.GetComponentsInChildren<Collider>(true))
        {
            bool isFoot = SimPhysicsConfig.IsFootCollider(c);
            c.sharedMaterial = isFoot ? foot : rob;
            if (isFoot) nFoot++;
        }
        Debug.Log($"{Tag} PhysicMaterial: chão={Describe(floor)} pés({nFoot})={Describe(foot)} robô={Describe(rob)}");

        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
        var rosGo = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
        rosGo.name = "ROSConnection";

        var simGo = new GameObject("Sim");
        var sc = simGo.AddComponent<SimController>();
        sc.rootBody = baseAB;
        sc.ground = ground;
        sc.simMode = true;
        sc.BuildJointMap();
        Debug.Log($"{Tag} Juntas mapeadas ({sc.MappedJointCount}): {string.Join(", ", sc.MappedJointNames)}");

        var cam = Camera.main;
        if (cam != null)
        {
            var follow = cam.gameObject.AddComponent<MirrorCameraFollow>();
            follow.target = baseAB.transform;
            cam.transform.position = baseAB.transform.position + follow.offset;
            cam.transform.LookAt(baseAB.transform.position);
        }

        Go2Sensors.AddSensors(scene, baseAB);

        if (!EditorSceneManager.SaveScene(scene, SimScenePath))
            throw new Exception($"{Tag} Falha ao salvar {SimScenePath}");
        if (!EditorBuildSettings.scenes.Any(s => s.path == SimScenePath))
            EditorBuildSettings.scenes = EditorBuildSettings.scenes
                .Append(new EditorBuildSettingsScene(SimScenePath, true)).ToArray();
        AssetDatabase.SaveAssets();
        Debug.Log($"{Tag} Cena salva em {SimScenePath}; Build Settings: " +
                  string.Join(", ", EditorBuildSettings.scenes.Select(s => s.path)));
    }

    static PhysicMaterial SaveMaterial(string name, SimMaterialConfig mc)
    {
        string path = $"{MaterialDir}/{name}.physicMaterial";
        var m = AssetDatabase.LoadAssetAtPath<PhysicMaterial>(path);
        if (m == null)
        {
            m = new PhysicMaterial(name);
            AssetDatabase.CreateAsset(m, path);
        }
        mc.Apply(m);
        EditorUtility.SetDirty(m);
        return m;
    }

    static string Describe(PhysicMaterial m) =>
        m == null ? "nenhum" : $"{m.name}(s={m.staticFriction} d={m.dynamicFriction} {m.frictionCombine})";

    static bool Same(PhysicMaterial m, SimMaterialConfig c) =>
        m != null && Mathf.Approximately(m.staticFriction, c.static_friction) &&
        Mathf.Approximately(m.dynamicFriction, c.dynamic_friction) &&
        m.frictionCombine == SimMaterialConfig.ParseCombine(c.friction_combine);

    // Confere a cena Sim, o JSON e as configurações do ROS. Lança exceção se algo estiver errado.
    public static void VerifySim()
    {
        var problems = new List<string>();
        void Check(bool ok, string msg) { if (!ok) problems.Add(msg); }

        // JSON gerado e atualizado em relação ao YAML.
        var cfg = SimPhysicsConfig.Load(ConfigPath);
        string yaml = RepoPath("config/go2_physics.yaml");
        string sha;
        using (var h = SHA256.Create())
            sha = BitConverter.ToString(h.ComputeHash(File.ReadAllBytes(yaml))).Replace("-", "").ToLowerInvariant();
        Check(sha == cfg.source_sha256, "go2_physics.json desatualizado: rode python3 scripts/gen_unity_physics.py");
        Check(cfg.fixed_timestep > 0f && cfg.fixed_timestep <= 0.005f, $"fixed_timestep {cfg.fixed_timestep}");
        Check(cfg.step_test != null && cfg.step_test.joint_names.Length == 12, "step_test ausente no JSON");
        Debug.Log($"{Tag} Config: dt={cfg.fixed_timestep} solver={cfg.solver_iterations}/{cfg.solver_velocity_iterations} " +
                  $"stiffness_scale={cfg.stiffness_scale} armature={cfg.joint_armature}x({cfg.armature_scale_hip}/{cfg.armature_scale_thigh}/{cfg.armature_scale_calf}) " +
                  $"torque={cfg.torque_hip}/{cfg.torque_thigh}/{cfg.torque_calf} kp/kd={cfg.kp_default}/{cfg.kd_default} " +
                  $"comando={cfg.command_mode} sha256 ok={sha == cfg.source_sha256}");

        Check(File.Exists(SimScenePath), $"cena {SimScenePath} não existe");
        if (!File.Exists(SimScenePath)) throw new Exception($"{Tag} {string.Join("; ", problems)}");
        var scene = EditorSceneManager.OpenScene(SimScenePath, OpenSceneMode.Single);
        var all = scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)).ToArray();
        int missing = all.Sum(t => GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject));
        Check(missing == 0, $"{missing} scripts ausentes");

        var scs = all.Select(t => t.GetComponent<SimController>()).Where(c => c != null).ToArray();
        Check(scs.Length == 1, $"{scs.Length} SimController na cena (esperado 1)");
        var mcs = all.Select(t => t.GetComponent<MirrorController>()).Where(c => c != null && c.enabled && c.mirrorMode).ToArray();
        Check(mcs.Length == 0, "MirrorController ativo na cena Sim (modos exclusivos)");
        var sc = scs.FirstOrDefault();
        if (sc != null)
        {
            Check(sc.simMode, "simMode desligado");
            Check(sc.rootBody != null && sc.rootBody.name == "base" && sc.rootBody.isRoot, "rootBody não é o link 'base'");
            Check(sc.rootBody != null && !sc.rootBody.immovable, "raiz immovable (no modo Sim ela é móvel)");
            var mapped = sc.MappedJointNames.ToArray();
            var faltando = MirrorController.Go2JointNames.Except(mapped).ToArray();
            Check(faltando.Length == 0 && mapped.Length == 12, $"juntas não mapeadas: {string.Join(",", faltando)}");
            foreach (var n in MirrorController.Go2JointNames)
                Check(sc.TryGetJoint(n, out var ab) && ab.jointType == ArticulationJointType.RevoluteJoint,
                      $"junta {n} sem ArticulationBody revoluto");
            Check(sc.ground != null, "SimController sem chão");
            if (sc.ground != null)
                Check(Same(sc.ground.sharedMaterial, cfg.floor_material), $"material do chão {Describe(sc.ground.sharedMaterial)}");
            var cols = sc.rootBody.transform.root.GetComponentsInChildren<Collider>(true);
            var feet = cols.Where(SimPhysicsConfig.IsFootCollider).ToArray();
            Check(feet.Length == 4, $"{feet.Length} colisores de pé (esperado 4)");
            Check(feet.All(c => Same(c.sharedMaterial, cfg.foot_material)), "pé sem o material Go2Foot do JSON");
            Check(cols.Except(feet).All(c => Same(c.sharedMaterial, cfg.robot_material)), "colisor do robô sem o material Go2Robot");
            var ctrl = sc.rootBody.transform.root.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
            Check(ctrl == null || !ctrl.enabled, "Controller do URDF Importer ativo");

            // Conversão das unidades no drive: alvo em grau, kp/kd em N.m/rad (doc 2022.3).
            if (sc.TryGetJoint("FL_thigh_joint", out var th))
            {
                var backup = th.xDrive;
                cfg.SetDrive(th, "FL_thigh_joint", 0.5f, 60f, 2f);
                var d = th.xDrive;
                th.xDrive = backup;
                Check(Mathf.Abs(d.target - 0.5f * Mathf.Rad2Deg) < 1e-3f, $"target {d.target} (esperado {0.5f * Mathf.Rad2Deg} grau)");
                Check(Mathf.Abs(d.stiffness - 60f * cfg.stiffness_scale) < 1e-4f, $"stiffness {d.stiffness}");
                Check(Mathf.Abs(d.forceLimit - cfg.torque_thigh) < 1e-4f, $"forceLimit {d.forceLimit}");
                Debug.Log($"{Tag} Drive FL_thigh (0,5 rad, kp 60, kd 2): target={d.target:F3}° stiffness={d.stiffness} " +
                          $"damping={d.damping} forceLimit={d.forceLimit}");
            }
        }

        Go2Sensors.Check(all, problems);

        var conns = all.Select(t => t.GetComponent<ROSConnection>()).Where(c => c != null).ToArray();
        Check(conns.Length == 1, $"{conns.Length} ROSConnection na cena (esperado 1)");
        foreach (var c in conns)
            Check(c.RosIPAddress == "127.0.0.1" && c.RosPort == 10000 && c.ConnectOnStart, $"ROSConnection = {c.RosIPAddress}:{c.RosPort}");
#if !ROS2
        problems.Add("scripts compilados sem o define ROS2");
#endif
        Check(EditorBuildSettings.scenes.Any(s => s.path == SimScenePath && s.enabled), "Sim fora do Build Settings");

        if (problems.Count > 0)
            throw new Exception($"{Tag} Cena Sim com problemas: {string.Join("; ", problems)}");
        Debug.Log($"{Tag} Verificação Sim OK");
    }

    // ---- Pontos de entrada para -executeMethod ----

    public static void BuildSimBatch() => Go2Importer.Run(BuildSim);

    public static void VerifySimBatch() => Go2Importer.Run(VerifySim);

    // Teste de degrau (base fixa) em Play. Opções:
    //   -stepOut <csv>          padrão logs/step_unity.csv (com os parâmetros do JSON)
    //   -stepVariants "<nome>:campo=valor,campo=valor;<nome>:..."   varredura de ajuste; cada
    //                           variante grava <stepSweepDir>/<nome>.csv (campos do go2_physics.json)
    //   -stepSweepDir <dir>     padrão logs/step_sweep
    //   -stepJoint <junta>      troca a junta do degrau (padrão: a do logs/step_mujoco_meta.json)
    //   -stepAmp <rad>          troca a amplitude do degrau
    public static void StepTestBatch() => Go2SimPlay.Begin(Go2SimPlay.Kind.Step, 0f);

    // Trote em Play, recebendo /joint_commands. Opção: -simSeconds <s> (padrão 30).
    public static void PlayTestBatch()
    {
        float secs = float.TryParse(Go2Importer.Arg("-simSeconds"), NumberStyles.Float, CultureInfo.InvariantCulture, out var s) ? s : 30f;
        Go2SimPlay.Begin(Go2SimPlay.Kind.Trot, secs);
    }
}

// Testes em Play. Sobrevivem ao domain reload da entrada em Play via SessionState.
[InitializeOnLoad]
static class Go2SimPlay
{
    public enum Kind { Step = 1, Trot = 2 }
    const string KeyKind = "Go2SimPlay.kind";
    const string KeySeconds = "Go2SimPlay.seconds";
    const string KeyRequested = "Go2SimPlay.requested";
    const string Tag = Go2Sim.Tag;
    const float MinHz = 30f;
    const float Settle = 3f;        // s depois do 1o comando (mistura de 1 s + acomodação) antes de medir

    static double s_PlayStart = -1, s_FirstCmd = -1, s_NextSample;
    static readonly List<string> s_Failures = new List<string>();
    static readonly List<float> s_H = new List<float>();
    static readonly List<string> s_Rows = new List<string>();
    static float s_MinHz = float.MaxValue, s_MaxHz, s_MaxTilt, s_Path;
    static Vector3 s_LastPos;
    static double s_PhysStart;

    static Go2SimPlay()
    {
        if (SessionState.GetInt(KeyKind, 0) != 0) EditorApplication.update += Tick;
    }

    public static void Begin(Kind kind, float seconds)
    {
        try
        {
            EditorSceneManager.OpenScene(Go2Sim.SimScenePath, OpenSceneMode.Single);
            SessionState.SetInt(KeyKind, (int)kind);
            SessionState.SetFloat(KeySeconds, seconds);
            SessionState.SetFloat(KeyRequested, (float)EditorApplication.timeSinceStartup);
            EditorApplication.update += Tick;
            Debug.Log($"{Tag} Entrando em Play ({kind})");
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
        var sc = UnityEngine.Object.FindObjectOfType<SimController>();
        if (s_PlayStart < 0)
        {
            s_PlayStart = now;
            Application.targetFrameRate = 60;
            Debug.Log($"{Tag} Em Play (gráficos: {SystemInfo.graphicsDeviceType})");
            return; // deixa Awake/Start rodarem
        }
        if (sc == null || sc.Config == null) { Finish("SimController não encontrado/configurado em Play"); return; }
        try
        {
            if ((Kind)SessionState.GetInt(KeyKind, 0) == Kind.Step) { RunStep(sc); Finish(null); }
            else TickTrot(sc, now);
        }
        catch (Exception e) { Finish(e.ToString()); }
    }

    // ---- Degrau ----

    static void RunStep(SimController sc)
    {
        var baseCfg = JsonUtility.FromJson<SimPhysicsConfig>(JsonUtility.ToJson(sc.Config));
        var st = baseCfg.step_test;
        string jArg = Go2Importer.Arg("-stepJoint"), aArg = Go2Importer.Arg("-stepAmp");
        if (!string.IsNullOrEmpty(jArg))
        {
            if (Array.IndexOf(st.joint_names, jArg) < 0)
                throw new Exception($"-stepJoint {jArg} inválida; válidas: {string.Join(", ", st.joint_names)}");
            st.joint = jArg;
        }
        if (!string.IsNullOrEmpty(aArg)) st.amplitude_rad = float.Parse(aArg, CultureInfo.InvariantCulture);
        Debug.Log($"{Tag} Degrau: {st.joint} +{st.amplitude_rad} rad em t={st.t_step_s} s, {st.duration_s} s, " +
                  $"kp={st.kp} kd={st.kd}, base a {st.base_height_m} m, dt={baseCfg.fixed_timestep}");
        string variants = Go2Importer.Arg("-stepVariants");
        if (!string.IsNullOrEmpty(variants))
        {
            string dir = Go2Importer.Arg("-stepSweepDir") ?? Go2Sim.RepoPath("logs/step_sweep");
            foreach (var v in variants.Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var parts = v.Split(new[] { ':' }, 2);
                var cfg = JsonUtility.FromJson<SimPhysicsConfig>(JsonUtility.ToJson(baseCfg));
                if (parts.Length > 1)
                    foreach (var kv in parts[1].Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries))
                        SetField(cfg, kv);
                var rows = SimStepTest.Run(sc, cfg);
                string path = Path.Combine(dir, parts[0].Trim() + ".csv");
                SimStepTest.WriteCsv(path, rows);
                Debug.Log($"{Tag} Variante {v} -> {path} ({Summary(rows, st)})");
            }
        }
        var baseRows = SimStepTest.Run(sc, baseCfg);
        string outPath = Go2Importer.Arg("-stepOut") ?? Go2Sim.RepoPath("logs/step_unity.csv");
        SimStepTest.WriteCsv(outPath, baseRows);
        Debug.Log($"{Tag} Degrau gravado em {outPath} ({baseRows.Count} linhas; {Summary(baseRows, st)})");
    }

    static void SetField(SimPhysicsConfig cfg, string kv)
    {
        var p = kv.Split('=');
        var f = typeof(SimPhysicsConfig).GetField(p[0].Trim());
        if (f == null) throw new Exception($"campo desconhecido em -stepVariants: {p[0]}");
        object val = f.FieldType == typeof(int) ? int.Parse(p[1], CultureInfo.InvariantCulture)
                   : f.FieldType == typeof(bool) ? bool.Parse(p[1])
                   : f.FieldType == typeof(float) ? (object)float.Parse(p[1], CultureInfo.InvariantCulture)
                   : f.FieldType == typeof(string[]) ? p[1].Split('|')   // listas: a|b|c
                   : p[1];
        f.SetValue(cfg, val);
    }

    static string Summary(List<SimStepTest.Sample> rows, SimStepTestConfig st)
    {
        var after = rows.Where(r => r.t >= st.t_step_s - 1e-9).ToList();
        float y0 = after[0].position, yf = rows.Where(r => r.t >= rows[rows.Count - 1].t - 0.1).Average(r => r.position);
        float amp = yf - y0;
        double t10 = Cross(after, y0, amp, 0.1f), t90 = Cross(after, y0, amp, 0.9f);
        float peak = after.Max(r => (r.position - y0) / amp);
        return string.Format(CultureInfo.InvariantCulture, "y0={0:F4} final={1:F4} erro={2:F4} rad subida10-90={3:F1} ms overshoot={4:F2} %",
                             y0, yf, after[0].target - yf, (t90 - t10) * 1000, Math.Max(0, peak - 1) * 100);
    }

    static double Cross(List<SimStepTest.Sample> a, float y0, float amp, float lvl)
    {
        for (int k = 1; k < a.Count; k++)
        {
            float ya = (a[k - 1].position - y0) / amp, yb = (a[k].position - y0) / amp;
            if (yb >= lvl) return a[k - 1].t + (lvl - ya) * (a[k].t - a[k - 1].t) / (yb - ya);
        }
        return double.NaN;
    }

    // ---- Trote ----

    static void TickTrot(SimController sc, double now)
    {
        float secs = SessionState.GetFloat(KeySeconds, 30f);
        double t = now - s_PlayStart;
        if (s_FirstCmd < 0)
        {
            if (sc.CommandsReceived > 0)
            {
                s_FirstCmd = now;
                s_NextSample = now;
                Debug.Log($"{Tag} Primeiro /joint_commands em t={t:F1} s; medindo de {Settle} s a {Settle + secs} s depois dele");
            }
            else if (t > 30) Finish("nenhum /joint_commands em 30 s: o scripts/run_sim.sh está rodando?");
            return;
        }
        double tc = now - s_FirstCmd;
        if (now < s_NextSample) return;
        s_NextSample += 0.1;

        var basePos = sc.rootBody.transform.position;
        float hz = sc.CommandHz, h = sc.BodyHeight, tilt = sc.TiltDeg;
        s_Rows.Add(string.Format(CultureInfo.InvariantCulture, "{0:F2},{1:F3},{2:F1},{3:F4},{4:F2},{5:F4},{6:F4},{7:F4},{8:F4}",
            tc, Time.timeAsDouble, hz, h, tilt, sc.ReferenceHeight, basePos.x, basePos.z, sc.CommandsReceived));
        if (tc < Settle) { s_LastPos = basePos; return; }
        if (s_H.Count == 0) s_PhysStart = Time.timeAsDouble - tc;

        s_H.Add(h);
        s_MinHz = Mathf.Min(s_MinHz, hz);
        s_MaxHz = Mathf.Max(s_MaxHz, hz);
        s_MaxTilt = Mathf.Max(s_MaxTilt, tilt);
        s_Path += Vector2.Distance(new Vector2(basePos.x, basePos.z), new Vector2(s_LastPos.x, s_LastPos.z));
        s_LastPos = basePos;
        if (sc.Fallen) s_Failures.Add($"t={tc:F1}s caiu: altura {h:F3} m inclinação {tilt:F1}°");
        if (s_H.Count % 20 == 1)
            Debug.Log($"{Tag} t={tc:F1}s /joint_commands={hz:F1} Hz altura={h:F3} m (MuJoCo {sc.ReferenceHeight:F3}) " +
                      $"inclinação={tilt:F1}° pos=({basePos.x:F2}, {basePos.z:F2}) tempo físico={Time.timeAsDouble:F1}s");
        if (tc >= Settle + secs) FinishTrot(sc, secs, tc);
    }

    static void FinishTrot(SimController sc, float secs, double tc)
    {
        var h = s_H.ToArray();
        float mean = h.Average(), min = h.Min(), max = h.Max();
        float std = Mathf.Sqrt(h.Select(x => (x - mean) * (x - mean)).Average());
        int n5 = Mathf.Min(50, h.Length / 2);
        float first = h.Take(n5).Average(), last = h.Skip(h.Length - n5).Average();
        Debug.Log(string.Format(CultureInfo.InvariantCulture,
            "{0} Resumo trote ({1:F0} s, {2} amostras a 10 Hz): /joint_commands mín={3:F1} máx={4:F1} Hz | altura mín={5:F3} " +
            "média={6:F3} máx={7:F3} m desvio={8:F4} m | 5 s iniciais={9:F3} finais={10:F3} m | inclinação máx={11:F1}° | " +
            "caminho percorrido={12:F2} m | tempo físico/tempo real={13:F3}",
            Tag, secs, h.Length, s_MinHz, s_MaxHz, min, mean, max, std, first, last, s_MaxTilt, s_Path,
            (Time.timeAsDouble - s_PhysStart) / tc));
        if (s_MinHz < MinHz) s_Failures.Add($"taxa mínima {s_MinHz:F1} Hz < {MinHz}");
        if (std > 0.02f) s_Failures.Add($"altura instável (desvio {std:F3} m > 0,02)");
        if (Mathf.Abs(last - first) > 0.03f) s_Failures.Add($"altura derivou {first:F3} -> {last:F3} m");
        if (s_Path < 0.5f) s_Failures.Add($"quase não andou ({s_Path:F2} m)");

        string csv = Go2Sim.RepoPath("logs/sim_trot_unity.csv");
        Directory.CreateDirectory(Path.GetDirectoryName(csv));
        File.WriteAllText(csv, "t_since_first_cmd,physics_time,cmd_hz,body_height,tilt_deg,mujoco_height,x,z,cmds\n" +
                               string.Join("\n", s_Rows) + "\n");
        Debug.Log($"{Tag} Amostras em {csv}");
        Finish(null);
    }

    static void Finish(string error)
    {
        EditorApplication.update -= Tick;
        SessionState.EraseInt(KeyKind);
        if (error != null) s_Failures.Add(error);
        if (s_Failures.Count > 0)
        {
            Debug.LogError($"{Tag} TESTE FALHOU: {string.Join("; ", s_Failures.Take(10))}");
            EditorApplication.Exit(1);
        }
        else
        {
            Debug.Log($"{Tag} TESTE OK");
            EditorApplication.Exit(0);
        }
    }
}
