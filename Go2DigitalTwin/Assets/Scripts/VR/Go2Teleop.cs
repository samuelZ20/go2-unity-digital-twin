// Teleoperação do Go2 pelos controles de VR (OpenXR ou XR Device Simulator), publicada em ROS 2.
//
// - Stick do controle esquerdo (Primary2DAxis): y -> /cmd_vel linear.x (até maxLinear m/s),
//   x -> /cmd_vel angular.z (stick para a direita = girar para a direita = angular.z negativo,
//   regra da mão direita do ROS, z para cima). Zona morta em volta do centro.
// - Botão primário (A/X) de qualquer controle: alterna deitar/levantar em /go2/sit (std_msgs/Bool).
//
// /cmd_vel sai a publishRate Hz (zero com o stick solto, para o robô parar). /go2/sit sai na troca
// e a cada 1 s. O MuJoCo (sim/simulate_python/unitree_mujoco_ros2.py --gait teleop) assina os dois
// e move o robô; a Unity (cena VR = cena Sim) segue o /joint_commands que o MuJoCo publica.
//
// No XR Device Simulator: segure Left Shift (controle esquerdo) e use W/A/S/D para o stick e B para o
// botão primário.

using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.InputSystem;

public class Go2Teleop : MonoBehaviour
{
    public string cmdVelTopic = "/cmd_vel";
    public string sitTopic = "/go2/sit";
    [Tooltip("m/s com o stick todo para a frente")] public float maxLinear = 0.5f;
    [Tooltip("rad/s com o stick todo para o lado")] public float maxAngular = 1.0f;
    [Range(0f, 0.9f)] public float deadzone = 0.15f;
    public float publishRate = 20f;

    public const string MoveBinding = "<XRController>{LeftHand}/{Primary2DAxis}";
    public static readonly string[] SitBindings =
        { "<XRController>{LeftHand}/{PrimaryButton}", "<XRController>{RightHand}/{PrimaryButton}" };

    // Estado para testes e depuração.
    public float LastLinear { get; private set; }
    public float LastAngular { get; private set; }
    public bool Sit { get; private set; }
    public int CmdPublished { get; private set; }
    public int SitPublished { get; private set; }
    public float MaxLinearSent { get; private set; }

    ROSConnection m_Ros;
    InputAction m_Move, m_Sit;
    float m_NextCmd, m_NextSit;

    void Awake()
    {
        m_Move = new InputAction("Go2Move", InputActionType.Value, MoveBinding, expectedControlType: "Vector2");
        m_Sit = new InputAction("Go2Sit", InputActionType.Button);
        foreach (var b in SitBindings) m_Sit.AddBinding(b);
    }

    void OnEnable()
    {
        m_Move.Enable();
        m_Sit.Enable();
    }

    void OnDisable()
    {
        m_Move.Disable();
        m_Sit.Disable();
    }

    void OnDestroy()
    {
        m_Move.Dispose();
        m_Sit.Dispose();
    }

    void Start()
    {
        m_Ros = ROSConnection.GetOrCreateInstance();
        m_Ros.RegisterPublisher<TwistMsg>(cmdVelTopic);
        m_Ros.RegisterPublisher<BoolMsg>(sitTopic);
    }

    static float Dead(float v, float dz) =>
        Mathf.Abs(v) <= dz ? 0f : Mathf.Sign(v) * (Mathf.Abs(v) - dz) / (1f - dz);

    void Update()
    {
        if (m_Sit.WasPressedThisFrame())
        {
            Sit = !Sit;
            m_NextSit = 0f; // publica já
            Debug.Log($"[Go2Teleop] {(Sit ? "deitar" : "levantar")}");
        }

        var stick = Vector2.ClampMagnitude(m_Move.ReadValue<Vector2>(), 1f);
        LastLinear = Dead(stick.y, deadzone) * maxLinear;
        LastAngular = -Dead(stick.x, deadzone) * maxAngular;

        float now = Time.unscaledTime;
        if (now >= m_NextCmd)
        {
            // Próximo instante pela grade de 1/publishRate (now + período perderia taxa com o quadro
            // quantizado); depois de uma pausa longa, recomeça daqui em vez de publicar em rajada.
            m_NextCmd += 1f / publishRate;
            if (now - m_NextCmd > 1f / publishRate) m_NextCmd = now + 1f / publishRate;
            m_Ros.Publish(cmdVelTopic, new TwistMsg(new Vector3Msg(LastLinear, 0, 0), new Vector3Msg(0, 0, LastAngular)));
            CmdPublished++;
            if (LastLinear > MaxLinearSent) MaxLinearSent = LastLinear;
        }
        if (now >= m_NextSit)
        {
            m_NextSit = now + 1f;
            m_Ros.Publish(sitTopic, new BoolMsg(Sit));
            SitPublished++;
        }
    }
}
