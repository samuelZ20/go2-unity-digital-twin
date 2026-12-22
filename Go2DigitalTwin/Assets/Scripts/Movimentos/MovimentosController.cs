// Cena Movimentos: o Go2 faz os movimentos do MovimentosCatalogo ao clicar nos botões, só com o
// Play da Unity, sem ROS e sem MuJoCo (docs/movimentos.md).
//
// - Física igual à do modo Sim: passo, solver, massas, armature, atrito seco das juntas e
//   PhysicMaterial vêm de Assets/StreamingAssets/go2_physics.json (SimPhysicsConfig). Ganhos dos
//   drives: kp/kd padrão do trote (60 / 2, go2_gait.py), torque limitado ao do MJCF.
// - Juntas controladas só pelo xDrive (SimPhysicsConfig.SetDrive: alvo rad -> grau).
// - Ao apertar Play, o robô começa deitado (MovimentosCatalogo.PoseInicial): a raiz é colocada logo
//   acima do chão e as juntas recebem a pose pelo jointPosition (coordenadas reduzidas da
//   articulação, não o Transform). Depois disso só os drives movem as juntas.
// - Executar(nome): chamado pelos botões. Movimento com quadros: interpola (smoothstep) dos alvos
//   atuais até cada pose. Parar: interrompe e mantém as juntas travadas nos alvos atuais.
// - Mede, a cada passo de física, a altura do corpo, a folga dos colisores e dos pés até o chão e a
//   distância das juntas aos limites do URDF (para o HUD e para o Go2Movimentos.TestBatch).

using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UI;

public class MovimentosController : MonoBehaviour
{
    [Tooltip("ArticulationBody raiz (link 'base').")]
    public ArticulationBody rootBody;
    [Tooltip("Colisor do chão; as alturas são medidas a partir do topo dele.")]
    public Collider ground;
    [Tooltip("Texto de estado (opcional).")]
    public Text statusText;
    [Tooltip("Altura (m) da raiz acima do chão ao começar deitado. Fica um pouco acima da altura da " +
             "pose sem peso (mais baixo, o robô nasceria com os pés dentro do chão): ele cai ~2,5 cm e " +
             "assenta em ~0,104 m. Ao mudar a PoseInicial, confira com o Go2Movimentos.TestBatch.")]
    public float alturaInicial = 0.13f;
    public string configFile = SimPhysicsConfig.FileName;

    [SerializeField] string[] jointNames = new string[0];
    [SerializeField] ArticulationBody[] jointBodies = new ArticulationBody[0];

    SimPhysicsConfig m_Cfg;
    readonly Dictionary<string, ArticulationBody> m_Joints = new Dictionary<string, ArticulationBody>();
    readonly float[] m_Target = new float[12];
    readonly float[] m_Lower = new float[12], m_Upper = new float[12];   // rad, do xDrive (URDF)
    ArticulationBody[] m_Ordered, m_Parents;   // na ordem de MirrorController.Go2JointNames
    Collider[] m_Feet, m_Others;
    Movimento m_Atual;
    float[] m_From;
    float m_T0;
    bool m_Ready;
    bool m_Measuring;   // as medidas começam depois do 1o passo de física (antes dele os links ainda
                        // estão na pose da cena: o TeleportRoot e o jointPosition valem no passo)

    // ---- Estado exposto (HUD e teste) ----
    public bool IsReady => m_Ready;
    public SimPhysicsConfig Config => m_Cfg;
    public string Estado { get; private set; } = "Iniciando";
    public string UltimoMovimento { get; private set; } = "";
    public bool EmMovimento => m_Atual != null;
    public float BodyHeight { get; private set; }
    public float TiltDeg { get; private set; }
    public IReadOnlyList<string> MappedJointNames => jointNames;
    public float[] Alvos => (float[])m_Target.Clone();

    // Extremos desde o último ResetStats.
    public float MinBodyHeight { get; private set; }
    public float MinFootGap { get; private set; }       // m; < 0 = pé abaixo do topo do chão
    public float MinOtherGap { get; private set; }      // m; demais colisores do robô
    public float MaxLimitExcess { get; private set; }   // rad; > 0 = junta além do limite do URDF
    public float MinLimitMargin { get; private set; }   // rad; folga mínima até um limite
    public string MinLimitJoint { get; private set; } = "";
    public float MaxTiltDeg { get; private set; }
    public float MinFootGapTime { get; private set; }       // Time.fixedTime do pior caso
    public float MaxLimitExcessTime { get; private set; }

    public void ResetStats()
    {
        MinBodyHeight = MinFootGap = MinOtherGap = MinLimitMargin = float.MaxValue;
        MaxLimitExcess = float.MinValue;
        MaxTiltDeg = 0f;
        MinLimitJoint = "";
    }

    public bool TryGetJoint(string name, out ArticulationBody body)
    {
        if (m_Joints.Count == 0) RebuildDictionary();
        return m_Joints.TryGetValue(name, out body);
    }

    // UrdfJoint.jointName -> ArticulationBody do link filho (mesmo mapa do SimController).
    public void BuildJointMap()
    {
        var names = new List<string>();
        var bodies = new List<ArticulationBody>();
        foreach (var uj in rootBody.GetComponentsInChildren<Unity.Robotics.UrdfImporter.UrdfJoint>(true))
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
        if (rootBody == null) { Debug.LogError("[Movimentos] rootBody não definido"); enabled = false; return; }
        try
        {
            m_Cfg = SimPhysicsConfig.Load(System.IO.Path.Combine(Application.streamingAssetsPath, configFile));
        }
        catch (System.Exception e)
        {
            Debug.LogError($"[Movimentos] Falha ao ler {configFile}: {e.Message}");
            enabled = false;
            return;
        }
        if (jointNames.Length == 0 || System.Array.Exists(jointBodies, b => b == null)) BuildJointMap();
        else RebuildDictionary();
        var names = MirrorController.Go2JointNames;
        m_Ordered = new ArticulationBody[names.Length];
        m_Parents = new ArticulationBody[names.Length];
        for (int i = 0; i < names.Length; i++)
        {
            if (!m_Joints.TryGetValue(names[i], out m_Ordered[i]))
            {
                Debug.LogError($"[Movimentos] junta {names[i]} não encontrada");
                enabled = false;
                return;
            }
            m_Parents[i] = SimPhysicsConfig.ParentBody(m_Ordered[i]);
            var d = m_Ordered[i].xDrive;
            m_Lower[i] = d.lowerLimit * Mathf.Deg2Rad;
            m_Upper[i] = d.upperLimit * Mathf.Deg2Rad;
        }

        var robot = rootBody.transform.root.gameObject;
        var ctrl = robot.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
        if (ctrl != null) ctrl.enabled = false;  // o controle de teclado do URDF Importer brigaria com os drives

        m_Cfg.ApplyGlobal();
        m_Cfg.ApplyBodies(robot, m_Joints);
        m_Cfg.ApplyMaterials(robot, ground, null, null, null, out _, out _, out _);
        foreach (var ab in robot.GetComponentsInChildren<ArticulationBody>(true)) ab.useGravity = true;
        var cols = robot.GetComponentsInChildren<Collider>(true);
        foreach (var c in cols) c.enabled = true;
        m_Feet = System.Array.FindAll(cols, SimPhysicsConfig.IsFootCollider);
        m_Others = System.Array.FindAll(cols, c => !SimPhysicsConfig.IsFootCollider(c));
        rootBody.immovable = false;
    }

    void Start()
    {
        if (m_Cfg == null) return;
        m_Cfg.ApplyGlobal();
        // Começa deitado: raiz logo acima do chão, juntas na pose inicial e paradas.
        float groundY = ground != null ? ground.bounds.max.y : 0f;
        var p = rootBody.transform.position;
        rootBody.TeleportRoot(new Vector3(p.x, groundY + alturaInicial, p.z), rootBody.transform.rotation);
        rootBody.velocity = Vector3.zero;
        rootBody.angularVelocity = Vector3.zero;
        var pose = MovimentosCatalogo.PoseInicial;
        for (int i = 0; i < m_Ordered.Length; i++)
        {
            m_Target[i] = Clamp(i, pose[i]);
            m_Ordered[i].jointPosition = new ArticulationReducedSpace(m_Target[i] * MirrorController.JointSign);
            m_Ordered[i].jointVelocity = new ArticulationReducedSpace(0f);
        }
        ApplyDrives();
        ResetStats();
        Estado = "Deitado (pose inicial)";
        m_Ready = true;
        Debug.Log($"[Movimentos] Pronto: dt={Time.fixedDeltaTime} s, juntas={m_Ordered.Length}, " +
                  $"kp/kd={m_Cfg.kp_default}/{m_Cfg.kd_default}, movimentos: " +
                  string.Join(", ", System.Array.ConvertAll(MovimentosCatalogo.Todos, m => m.Rotulo)));
    }

    // Chamado pelos botões (listener persistente com o nome do movimento).
    public void Executar(string nome)
    {
        var m = MovimentosCatalogo.Buscar(nome);
        if (m == null) { Debug.LogError($"[Movimentos] movimento desconhecido: {nome}"); return; }
        if (!m_Ready) return;
        UltimoMovimento = nome;
        if (m.parar)
        {
            m_Atual = null;   // os drives continuam nos alvos atuais: juntas travadas onde estão
            Estado = "Parado (juntas travadas nos alvos atuais)";
            return;
        }
        m_Atual = m;
        m_From = (float[])m_Target.Clone();
        m_T0 = Time.fixedTime;
        Estado = $"{m.Rotulo}...";
    }

    void FixedUpdate()
    {
        if (!m_Ready) return;
        for (int i = 0; i < m_Ordered.Length; i++) m_Cfg.ApplyFrictionLoss(m_Ordered[i], m_Parents[i]);
        if (m_Atual != null)
        {
            float t = Time.fixedTime - m_T0;
            float[] from = m_From;
            bool fim = true;
            foreach (var k in m_Atual.quadros)
            {
                if (t < k.duracao)
                {
                    float s = Mathf.Clamp01(t / k.duracao);
                    s = s * s * (3f - 2f * s);
                    for (int i = 0; i < 12; i++) m_Target[i] = Clamp(i, Mathf.Lerp(from[i], k.q[i], s));
                    fim = false;
                    break;
                }
                t -= k.duracao;
                from = k.q;
            }
            if (fim)
            {
                for (int i = 0; i < 12; i++) m_Target[i] = Clamp(i, from[i]);
                Estado = $"{m_Atual.Rotulo}: concluído";
                m_Atual = null;
            }
            ApplyDrives();
        }
        if (m_Measuring) Measure();
        m_Measuring = true;
    }

    float Clamp(int i, float q) => Mathf.Clamp(q, m_Lower[i], m_Upper[i]);

    void ApplyDrives()
    {
        for (int i = 0; i < m_Ordered.Length; i++)
            m_Cfg.SetDrive(m_Ordered[i], MirrorController.Go2JointNames[i], m_Target[i], m_Cfg.kp_default, m_Cfg.kd_default);
    }

    void Measure()
    {
        float groundY = ground != null ? ground.bounds.max.y : 0f;
        BodyHeight = rootBody.transform.position.y - groundY;
        TiltDeg = Vector3.Angle(rootBody.transform.up, Vector3.up);
        MinBodyHeight = Mathf.Min(MinBodyHeight, BodyHeight);
        MaxTiltDeg = Mathf.Max(MaxTiltDeg, TiltDeg);
        foreach (var c in m_Feet)
        {
            float gap = c.bounds.min.y - groundY;
            if (gap < MinFootGap) { MinFootGap = gap; MinFootGapTime = Time.fixedTime; }
        }
        foreach (var c in m_Others) MinOtherGap = Mathf.Min(MinOtherGap, c.bounds.min.y - groundY);
        for (int i = 0; i < m_Ordered.Length; i++)
        {
            float q = m_Ordered[i].jointPosition[0] * MirrorController.JointSign;
            float margin = Mathf.Min(q - m_Lower[i], m_Upper[i] - q);
            if (-margin > MaxLimitExcess) { MaxLimitExcess = -margin; MaxLimitExcessTime = Time.fixedTime; }
            if (margin < MinLimitMargin) { MinLimitMargin = margin; MinLimitJoint = MirrorController.Go2JointNames[i]; }
        }
    }

    void Update()
    {
        if (statusText != null && m_Ready)
            statusText.text = $"{Estado}\nAltura do corpo: {BodyHeight:F3} m   inclinação: {TiltDeg:F1}°";
    }
}
