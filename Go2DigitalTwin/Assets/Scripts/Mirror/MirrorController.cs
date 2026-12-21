// Modo Mirror: o gêmeo digital copia o estado publicado pelo MuJoCo via ROS 2.
//
//   /joint_states (sensor_msgs/JointState): ângulos das 12 juntas, em rad, com os nomes do URDF.
//   /odom (nav_msgs/Odometry): pose do link "base" no frame "odom" (FLU, z para cima).
//
// Convenções:
// - Pose: o ROS usa FLU (x frente, y esquerda, z cima) e a Unity usa RUF (x direita, y cima,
//   z frente). A conversão é feita só com o ROSGeometry (From<FLU>()), sem trocar eixos à mão:
//   posição Unity = (-y, z, x) e quaternion Unity = (-qy, qz, qx, -qw).
// - Raiz: o ArticulationBody raiz é o link "base" (filho do GameObject "go2_description" criado
//   pelo URDF Importer). Ele fica immovable e é movido com TeleportRoot, que trabalha em
//   coordenadas de mundo; por isso o deslocamento do GameObject pai não interfere. Como o
//   importador converte cada link com Ros2Unity, o frame do "base" na Unity é o próprio frame
//   do URDF expresso em RUF: rotação identidade no ROS = robô olhando para +z na Unity, sem 90°.
//   Se quiser posicionar o frame "odom" em outro lugar da cena, use o campo odomFrame.
// - Juntas: o nome da junta URDF está em UrdfJoint.jointName, no GameObject do link filho
//   (ex.: "FL_thigh_joint" fica no GameObject "FL_thigh"). O importador define
//   anchorRotation = FromToRotation(X, -axis_unity), o que compensa a troca de mão
//   (ROS destro, Unity canhoto): jointPosition positivo = rotação positiva do URDF. Por isso
//   JointSign = +1 (conferido no teste de integração, Go2Mirror.PlayTestBatch).
// - Drives: o ângulo é escrito direto em jointPosition (e jointVelocity = 0). O alvo do xDrive
//   recebe o mesmo valor só para não puxar a junta de volta; a gravidade e os colisores do robô
//   ficam desligados enquanto o espelho está ativo, para nada mexer no robô entre mensagens.
// - Exclusivo com o modo Sim (SimController): se os dois estiverem na cena, o Sim fica ativo e
//   este componente se desliga no Awake.

using System.Collections.Generic;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using Unity.Robotics.UrdfImporter;
using UnityEngine;

public class MirrorController : MonoBehaviour
{
    // Sinal aplicado aos ângulos recebidos (ver cabeçalho). Mude só se o importador mudar.
    public const float JointSign = 1f;

    public static readonly string[] Go2JointNames =
    {
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    };

    [Tooltip("Liga/desliga o espelho do estado recebido do ROS 2.")]
    public bool mirrorMode = true;

    public string jointStatesTopic = "/joint_states";
    public string odomTopic = "/odom";

    [Tooltip("ArticulationBody raiz (link 'base'), o mesmo frame do child_frame_id do /odom.")]
    public ArticulationBody rootBody;

    [Tooltip("Onde fica o frame 'odom' na cena. Vazio = origem do mundo.")]
    public Transform odomFrame;

    public bool applyOdomPose = true;

    [Tooltip("Passo da física usado no espelho. 0,01 s (100 Hz) evita o batimento com as mensagens de 50 Hz (mensagem pulada/duplicada). 0 = não altera.")]
    public float mirrorFixedDeltaTime = 0.01f;
    public bool showGui = true;

    // Mapa junta URDF -> ArticulationBody, preenchido no editor (Go2Mirror) ou no Awake.
    [SerializeField] string[] jointNames = new string[0];
    [SerializeField] ArticulationBody[] jointBodies = new ArticulationBody[0];

    readonly Dictionary<string, ArticulationBody> m_Joints = new Dictionary<string, ArticulationBody>();
    readonly Queue<float> m_JointTimes = new Queue<float>();
    readonly Queue<float> m_OdomTimes = new Queue<float>();
    const float RateWindow = 1f; // janela deslizante da taxa, em segundos

    JointStateMsg m_LastJoint;
    OdometryMsg m_LastOdom;
    bool m_NewJoint, m_NewOdom;
    bool m_MirrorApplied;
    ArticulationBody[] m_AllBodies;
    Collider[] m_Colliders;
    bool[] m_GravityBackup, m_ColliderBackup;

    // ---- Estado exposto (HUD e teste de integração) ----
    public float JointHz => Rate(m_JointTimes);
    public float OdomHz => Rate(m_OdomTimes);
    public JointStateMsg AppliedJointMsg { get; private set; }
    public OdometryMsg AppliedOdomMsg { get; private set; }
    public int MappedJointCount => jointNames.Length;
    public IReadOnlyList<string> MappedJointNames => jointNames;

    public bool TryGetJoint(string name, out ArticulationBody body)
    {
        if (m_Joints.Count == 0) RebuildDictionary();
        return m_Joints.TryGetValue(name, out body);
    }

    // Procura, abaixo da raiz, os UrdfJoint cujo jointName é uma das 12 juntas do Go2.
    // Chamado pelo script de editor ao montar a cena; também roda no Awake se o mapa estiver vazio.
    public void BuildJointMap()
    {
        var names = new List<string>();
        var bodies = new List<ArticulationBody>();
        var search = rootBody != null ? rootBody.transform : transform;
        foreach (var uj in search.GetComponentsInChildren<UrdfJoint>(true))
        {
            if (System.Array.IndexOf(Go2JointNames, uj.jointName) < 0) continue;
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
        // Modos exclusivos: com um SimController ativo na cena, o espelho fica desligado
        // (o SimController também desliga este componente no Awake dele).
        if (SimController.AnyActive())
        {
            mirrorMode = false;
            enabled = false;
            return;
        }
        if (mirrorFixedDeltaTime > 0f) Time.fixedDeltaTime = mirrorFixedDeltaTime;
        if (jointNames.Length == 0 || System.Array.Exists(jointBodies, b => b == null))
            BuildJointMap();
        else
            RebuildDictionary();
        if (m_Joints.Count != Go2JointNames.Length)
            Debug.LogWarning($"[Mirror] {m_Joints.Count} juntas mapeadas (esperado {Go2JointNames.Length})");

        // O Controller do URDF Importer (teclado) move os drives: não pode rodar junto. Desligado
        // no Awake para o Start dele (que cria os JointControl) nem chegar a rodar.
        var ctrl = rootBody != null
            ? rootBody.transform.root.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>()
            : null;
        if (ctrl != null) ctrl.enabled = false;
    }

    void Start()
    {
        if (rootBody != null)
        {
            rootBody.immovable = true;
            var robotRoot = rootBody.transform.root.gameObject;
            m_AllBodies = robotRoot.GetComponentsInChildren<ArticulationBody>(true);
            m_Colliders = robotRoot.GetComponentsInChildren<Collider>(true);
        }
        else
        {
            Debug.LogError("[Mirror] rootBody não definido");
        }

        var ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<JointStateMsg>(jointStatesTopic, OnJointState);
        ros.Subscribe<OdometryMsg>(odomTopic, OnOdom);
    }

    // Os callbacks do ROSConnection rodam no thread principal (no Update dele); aqui só se guarda
    // a última mensagem e o instante de chegada. A aplicação fica no FixedUpdate.
    void OnJointState(JointStateMsg msg)
    {
        m_LastJoint = msg;
        m_NewJoint = mirrorMode;
        m_JointTimes.Enqueue(Time.realtimeSinceStartup);
    }

    void OnOdom(OdometryMsg msg)
    {
        m_LastOdom = msg;
        m_NewOdom = mirrorMode;
        m_OdomTimes.Enqueue(Time.realtimeSinceStartup);
    }

    void Update()
    {
        Trim(m_JointTimes);
        Trim(m_OdomTimes);
        if (mirrorMode != m_MirrorApplied) SetMirrorPhysics(mirrorMode);
    }

    void FixedUpdate()
    {
        if (!mirrorMode || rootBody == null) return;
        if (!m_MirrorApplied) SetMirrorPhysics(true);

        if (m_NewOdom && applyOdomPose)
        {
            var pose = m_LastOdom.pose.pose;
            Vector3 pos = pose.position.From<FLU>();
            Quaternion rot = pose.orientation.From<FLU>();
            if (odomFrame != null)
            {
                pos = odomFrame.TransformPoint(pos);
                rot = odomFrame.rotation * rot;
            }
            rootBody.TeleportRoot(pos, rot);
            AppliedOdomMsg = m_LastOdom;
            m_NewOdom = false;
        }

        if (m_NewJoint)
        {
            var msg = m_LastJoint;
            int n = Mathf.Min(msg.name.Length, msg.position.Length);
            for (int i = 0; i < n; i++)
            {
                if (!m_Joints.TryGetValue(msg.name[i], out var ab) || ab.dofCount != 1) continue;
                float rad = JointSign * (float)msg.position[i];
                ab.jointPosition = new ArticulationReducedSpace(rad);
                ab.jointVelocity = new ArticulationReducedSpace(0f);
                var drive = ab.xDrive;           // mesmo alvo, para o drive não brigar
                drive.target = rad * Mathf.Rad2Deg;
                ab.xDrive = drive;
            }
            AppliedJointMsg = msg;
            m_NewJoint = false;
        }
    }

    // No espelho o robô é só um "boneco": sem gravidade e sem colisão (o chão empurraria os pés).
    void SetMirrorPhysics(bool on)
    {
        m_MirrorApplied = on;
        if (!on) { m_NewJoint = false; m_NewOdom = false; }  // ao religar, não aplica mensagem velha
        if (m_AllBodies == null) return;
        if (on)
        {
            m_GravityBackup = new bool[m_AllBodies.Length];
            for (int i = 0; i < m_AllBodies.Length; i++)
            {
                m_GravityBackup[i] = m_AllBodies[i].useGravity;
                m_AllBodies[i].useGravity = false;
            }
            m_ColliderBackup = new bool[m_Colliders.Length];
            for (int i = 0; i < m_Colliders.Length; i++)
            {
                m_ColliderBackup[i] = m_Colliders[i].enabled;
                m_Colliders[i].enabled = false;
            }
        }
        else if (m_GravityBackup != null)
        {
            for (int i = 0; i < m_AllBodies.Length; i++) m_AllBodies[i].useGravity = m_GravityBackup[i];
            for (int i = 0; i < m_Colliders.Length; i++) m_Colliders[i].enabled = m_ColliderBackup[i];
        }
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
        const float w = 240f;
        GUILayout.BeginArea(new Rect(Screen.width - w - 10f, 10f, w, 90f), GUI.skin.box);
        GUILayout.Label($"Mirror: {(mirrorMode ? "LIGADO" : "desligado")}");
        GUILayout.Label($"{jointStatesTopic}: {JointHz:F1} Hz");
        GUILayout.Label($"{odomTopic}: {OdomHz:F1} Hz");
        GUILayout.EndArea();
    }
}
