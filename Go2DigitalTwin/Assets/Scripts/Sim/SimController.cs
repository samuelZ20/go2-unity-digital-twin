// Modo Sim: o Go2 da Unity anda com a própria física (PhysX), seguindo os alvos do controlador de
// trote do MuJoCo.
//
//   /joint_commands (sensor_msgs/JointState, 50 Hz), mesmos nomes e ordem do /joint_states:
//     position[i] = alvo q_des [rad], velocity[i] = kd [N.m.s/rad], effort[i] = kp [N.m/rad]
//     (ver a seção "Tópico /joint_commands" de docs/tecnico.md). Não são velocidade nem torque.
//   /odom (opcional): só para mostrar na tela a altura do Go2 do MuJoCo, como referência.
//
// O que este componente faz:
// - Exclusivo com o MirrorController: se o modo Sim está ligado, ele desliga qualquer
//   MirrorController da cena no Awake (e o MirrorController também se desliga ao ver um
//   SimController ativo, ver MirrorController.Awake). Só um dos dois mexe no robô.
// - Raiz (link "base") móvel: immovable = false; o robô cai no chão e fica apoiado nos pés.
// - Física a 500 Hz (fixedDeltaTime = 0,002 s, de config/go2_physics.yaml) e solver do YAML.
// - Os alvos vão para o xDrive de cada junta: target em graus (rad * Rad2Deg), stiffness = kp e
//   damping = kd + damping da junta do MJCF, em N.m/rad e N.m.s/rad (unidades da documentação da
//   ArticulationDrive 2022.3, ver SimPhysicsConfig.cs), forceLimit = limite de torque do MJCF.
//   Sinal e eixo: os mesmos do MirrorController (JointSign = +1; o URDF Importer já compensa a
//   troca de mão na anchorRotation).
// - Atrito seco das juntas (frictionloss do MJCF) emulado com torques a cada passo, se ligado no
//   YAML (a jointFriction da Unity não é o mesmo atrito, ver SimPhysicsConfig.ApplyFrictionLoss).
// - Massa dos links sem <inertial>, armature, jointFriction e PhysicMaterial dos pés, do robô e do
//   chão vêm de Assets/StreamingAssets/go2_physics.json (gerado do config/go2_physics.yaml).
// - Ao chegar o primeiro comando, passa da pose atual para o alvo recebido em startupBlend
//   segundos (o MuJoCo também levanta o robô devagar), depois segue os alvos (hold ou linear).
// - Mostra na tela (OnGUI) o modo, os Hz recebidos e a altura do corpo.

using System.Collections.Generic;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.UrdfImporter;
using UnityEngine;

[DefaultExecutionOrder(-100)] // Awake antes do MirrorController, para desligá-lo a tempo
public class SimController : MonoBehaviour
{
    [Tooltip("Liga o modo Sim (física própria). Exclusivo com o modo Mirror.")]
    public bool simMode = true;

    public string jointCommandsTopic = "/joint_commands";
    [Tooltip("Tópico de referência só para a tela (altura do Go2 no MuJoCo). Vazio = não assina.")]
    public string referenceOdomTopic = "/odom";

    [Tooltip("ArticulationBody raiz (link 'base').")]
    public ArticulationBody rootBody;
    [Tooltip("Colisor do chão; a altura do corpo é medida a partir dele.")]
    public Collider ground;

    [Tooltip("Arquivo em StreamingAssets gerado por scripts/gen_unity_physics.py.")]
    public string configFile = SimPhysicsConfig.FileName;
    [Tooltip("Tempo (s) para ir da pose atual ao primeiro alvo recebido.")]
    public float startupBlend = 1.0f;
    public bool showGui = true;

    [SerializeField] string[] jointNames = new string[0];
    [SerializeField] ArticulationBody[] jointBodies = new ArticulationBody[0];

    readonly Dictionary<string, ArticulationBody> m_Joints = new Dictionary<string, ArticulationBody>();
    readonly Queue<float> m_CmdTimes = new Queue<float>();
    const float RateWindow = 1f;

    SimPhysicsConfig m_Cfg;
    JointStateMsg m_Last, m_Prev;
    readonly HashSet<string> m_WarnedGains = new HashSet<string>();
    float m_LastFixedTime, m_PrevFixedTime;  // Time.fixedTime na chegada (mesmo relógio do FixedUpdate)
    float m_FirstCmdTime = -1f;
    readonly Dictionary<string, float> m_StartPose = new Dictionary<string, float>();
    float m_RefHeight = float.NaN;
    bool m_Active;
    ArticulationBody[] m_Bodies;
    readonly Dictionary<string, ArticulationBody> m_Parents = new Dictionary<string, ArticulationBody>();
    float[] m_Mass;
    Vector3[] m_Inertia;
    Quaternion[] m_InertiaRot;

    // ---- Estado exposto (HUD e teste em batch) ----
    public SimPhysicsConfig Config => m_Cfg;
    public bool IsActive => m_Active;
    public float CommandHz => Rate(m_CmdTimes);
    public int CommandsReceived { get; private set; }
    public float BodyHeight { get; private set; }
    public float TiltDeg { get; private set; }
    public float ReferenceHeight => m_RefHeight;
    public bool Fallen => m_Cfg != null && (BodyHeight < m_Cfg.min_body_height || TiltDeg > m_Cfg.max_tilt_deg);
    public int MappedJointCount => jointNames.Length;
    public IReadOnlyList<string> MappedJointNames => jointNames;
    public PhysicMaterial FootMaterial { get; private set; }
    public PhysicMaterial FloorMaterial { get; private set; }
    public PhysicMaterial RobotMaterial { get; private set; }

    // Usado pelo MirrorController para saber se deve ficar desligado.
    public static bool AnyActive()
    {
        foreach (var s in FindObjectsOfType<SimController>())
            if (s.simMode && s.isActiveAndEnabled) return true;
        return false;
    }

    public bool TryGetJoint(string name, out ArticulationBody body)
    {
        if (m_Joints.Count == 0) RebuildDictionary();
        return m_Joints.TryGetValue(name, out body);
    }

    // Mesmo mapa do MirrorController: UrdfJoint.jointName -> ArticulationBody do link filho.
    public void BuildJointMap()
    {
        var names = new List<string>();
        var bodies = new List<ArticulationBody>();
        var search = rootBody != null ? rootBody.transform : transform;
        foreach (var uj in search.GetComponentsInChildren<UrdfJoint>(true))
        {
            if (System.Array.IndexOf(MirrorController.Go2JointNames, uj.jointName) < 0) continue;
            var ab = uj.GetComponent<ArticulationBody>();
            if (ab == null) continue;
            names.Add(uj.jointName);
            bodies.Add(ab);
        }
        jointNames = names.ToArray();
        jointBodies = bodies.ToArray();
        RebuildDictionary();
    }

    void RebuildDictionary()
    {
        m_Joints.Clear();
        for (int i = 0; i < jointNames.Length && i < jointBodies.Length; i++)
            if (jointBodies[i] != null) m_Joints[jointNames[i]] = jointBodies[i];
    }

    void Awake()
    {
        if (!simMode) { enabled = false; return; }

        // Valida o que o modo Sim precisa antes de desligar o espelho: se faltar algo, o Sim se
        // desliga sozinho e o MirrorController continua como estava.
        if (rootBody == null) { Debug.LogError("[Sim] rootBody não definido: modo Sim desligado"); enabled = false; return; }
        try
        {
            m_Cfg = SimPhysicsConfig.Load(System.IO.Path.Combine(Application.streamingAssetsPath, configFile));
        }
        catch (System.Exception e)
        {
            Debug.LogError($"[Sim] Falha ao ler {configFile}: {e.Message}. Modo Sim desligado.");
            enabled = false;
            return;
        }

        // Exclusividade: o modo Sim desliga o espelho.
        foreach (var mc in FindObjectsOfType<MirrorController>(true))
        {
            mc.mirrorMode = false;
            mc.enabled = false;
            Debug.Log($"[Sim] MirrorController em '{mc.name}' desligado (modo Sim ativo)");
        }
        m_Cfg.ApplyGlobal();

        if (jointNames.Length == 0 || System.Array.Exists(jointBodies, b => b == null)) BuildJointMap();
        else RebuildDictionary();
        if (m_Joints.Count != MirrorController.Go2JointNames.Length)
            Debug.LogWarning($"[Sim] {m_Joints.Count} juntas mapeadas (esperado {MirrorController.Go2JointNames.Length})");

        var robot = rootBody.transform.root.gameObject;
        var ctrl = robot.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
        if (ctrl != null) ctrl.enabled = false; // o Controller de teclado do URDF Importer brigaria com os drives

        // Massa e inércia originais (do URDF Importer), para ApplyConfig poder ser chamado de novo.
        m_Bodies = robot.GetComponentsInChildren<ArticulationBody>(true);
        m_Mass = new float[m_Bodies.Length];
        m_Inertia = new Vector3[m_Bodies.Length];
        m_InertiaRot = new Quaternion[m_Bodies.Length];
        for (int i = 0; i < m_Bodies.Length; i++)
        {
            m_Mass[i] = m_Bodies[i].mass;
            m_Inertia[i] = m_Bodies[i].inertiaTensor;
            m_InertiaRot[i] = m_Bodies[i].inertiaTensorRotation;
        }
        ApplyConfig(m_Cfg);
        foreach (var ab in m_Bodies) ab.useGravity = true;
        foreach (var c in robot.GetComponentsInChildren<Collider>(true)) c.enabled = true;

        // Até chegar comando: segura a pose atual com o kp/kd padrão do trote.
        foreach (var kv in m_Joints)
        {
            float q = kv.Value.jointPosition.dofCount > 0 ? kv.Value.jointPosition[0] : 0f;
            m_Cfg.SetDrive(kv.Value, kv.Key, q * MirrorController.JointSign, m_Cfg.kp_default, m_Cfg.kd_default);
        }
        rootBody.immovable = false;
        m_Active = true;
    }

    // (Re)aplica um conjunto de parâmetros: restaura massa/inércia do importador e aplica o YAML.
    // Usado no Awake e pelo teste de degrau (varredura de ajustes).
    public void ApplyConfig(SimPhysicsConfig cfg)
    {
        m_Cfg = cfg;
        for (int i = 0; i < m_Bodies.Length; i++)
        {
            m_Bodies[i].mass = m_Mass[i];
            m_Bodies[i].inertiaTensor = m_Inertia[i];
            m_Bodies[i].inertiaTensorRotation = m_InertiaRot[i];
        }
        cfg.ApplyGlobal();
        var robot = rootBody.transform.root.gameObject;
        cfg.ApplyBodies(robot, m_Joints);
        cfg.ApplyMaterials(robot, ground, FootMaterial, RobotMaterial, FloorMaterial,
                           out var foot, out var rob, out var floor);
        FootMaterial = foot; RobotMaterial = rob; FloorMaterial = floor;
    }

    // Para o controle por /joint_commands (o teste de degrau assume os drives).
    public void StopControl() => m_Active = false;

    void Start()
    {
        if (m_Cfg == null) { enabled = false; return; }
        // Reaplica o passo e o solver: garante os valores do YAML mesmo que outro script da cena
        // tenha mudado Time.fixedDeltaTime no Awake (o MirrorController retorna antes disso no modo Sim).
        m_Cfg.ApplyGlobal();
        rootBody.immovable = false;
        Debug.Log($"[Sim] Modo Sim: dt={Time.fixedDeltaTime} s, solver={Physics.defaultSolverIterations}/" +
                  $"{Physics.defaultSolverVelocityIterations}, comando={m_Cfg.command_mode}, juntas={m_Joints.Count}");

        var ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<JointStateMsg>(jointCommandsTopic, OnJointCommand);
        if (!string.IsNullOrEmpty(referenceOdomTopic))
            ros.Subscribe<OdometryMsg>(referenceOdomTopic, msg => m_RefHeight = (float)msg.pose.pose.position.z);
    }

    // Callback no thread principal (Update do ROSConnection): só guarda a mensagem.
    void OnJointCommand(JointStateMsg msg)
    {
        if (msg.name.Length == 0 || msg.position.Length < msg.name.Length) return;
        m_Prev = m_Last; m_PrevFixedTime = m_LastFixedTime;
        m_Last = msg; m_LastFixedTime = Time.fixedTime;
        m_CmdTimes.Enqueue(Time.realtimeSinceStartup);
        CommandsReceived++;
    }

    void Update() => Trim(m_CmdTimes);

    void FixedUpdate()
    {
        if (!m_Active) return;
        MeasureBody();
        foreach (var kv in m_Joints)
        {
            if (!m_Parents.TryGetValue(kv.Key, out var parent))
                m_Parents[kv.Key] = parent = SimPhysicsConfig.ParentBody(kv.Value);
            m_Cfg.ApplyFrictionLoss(kv.Value, parent);
        }
        if (m_Last == null) return;

        if (m_FirstCmdTime < 0f)
        {
            m_FirstCmdTime = Time.fixedTime;
            foreach (var kv in m_Joints) m_StartPose[kv.Key] = kv.Value.jointPosition[0] * MirrorController.JointSign;
        }
        float blend = startupBlend > 0f ? Mathf.Clamp01((Time.fixedTime - m_FirstCmdTime) / startupBlend) : 1f;
        blend = blend * blend * (3f - 2f * blend);

        // Interpolação linear entre os dois últimos comandos (atraso de um período) ou "hold".
        float alpha = 1f;
        bool linear = m_Cfg.command_mode == "linear" && m_Prev != null && m_LastFixedTime > m_PrevFixedTime;
        if (linear) alpha = Mathf.Clamp01((Time.fixedTime - m_LastFixedTime) / (m_LastFixedTime - m_PrevFixedTime));

        var msg = m_Last;
        for (int i = 0; i < msg.name.Length; i++)
        {
            if (!m_Joints.TryGetValue(msg.name[i], out var ab) || ab.dofCount != 1) continue;
            float q = (float)msg.position[i];
            if (linear && i < m_Prev.position.Length && i < m_Prev.name.Length && m_Prev.name[i] == msg.name[i])
                q = Mathf.Lerp((float)m_Prev.position[i], q, alpha);
            if (blend < 1f && m_StartPose.TryGetValue(msg.name[i], out var q0)) q = Mathf.Lerp(q0, q, blend);
            float kp = Gain(msg.effort, i, m_Cfg.kp_default, "kp (effort)");
            float kd = Gain(msg.velocity, i, m_Cfg.kd_default, "kd (velocity)");
            m_Cfg.SetDrive(ab, msg.name[i], q, kp, kd);
        }
    }

    // Ganho vindo do /joint_commands: ausente, NaN/infinito ou <= 0 vira o padrão do YAML (um
    // publicador com effort = 0 deixaria o robô mole). Avisa uma vez por campo.
    float Gain(double[] arr, int i, float fallback, string field)
    {
        if (i < arr.Length)
        {
            float g = (float)arr[i];
            if (!float.IsNaN(g) && !float.IsInfinity(g) && g > 0f) return g;
            if (m_WarnedGains.Add(field))
                Debug.LogWarning($"[Sim] {field} inválido em /joint_commands ({arr[i]}): usando {fallback} do YAML");
        }
        return fallback;
    }

    void MeasureBody()
    {
        float groundY = ground != null ? ground.bounds.max.y : 0f;
        BodyHeight = rootBody.transform.position.y - groundY;
        TiltDeg = Vector3.Angle(rootBody.transform.up, Vector3.up);
    }

    void Trim(Queue<float> q)
    {
        float limit = Time.realtimeSinceStartup - RateWindow;
        while (q.Count > 0 && q.Peek() < limit) q.Dequeue();
    }

    float Rate(Queue<float> q)
    {
        Trim(q);
        return q.Count / RateWindow;
    }

    void OnGUI()
    {
        if (!showGui) return;
        const float w = 260f;
        GUILayout.BeginArea(new Rect(Screen.width - w - 10f, 10f, w, 110f), GUI.skin.box);
        GUILayout.Label($"Modo: {(m_Active ? "SIM (física PhysX)" : "Sim desligado")}");
        GUILayout.Label($"{jointCommandsTopic}: {CommandHz:F1} Hz ({CommandsReceived} msgs)");
        GUILayout.Label($"Altura do corpo: {BodyHeight:F3} m  inclinação {TiltDeg:F1}°");
        if (!float.IsNaN(m_RefHeight)) GUILayout.Label($"Altura no MuJoCo (/odom): {m_RefHeight:F3} m");
        if (Fallen) GUILayout.Label("CAIU");
        GUILayout.EndArea();
    }
}
