// Estado do Go2 da Unity (modo Sim) em ROS 2, no mesmo formato que o MuJoCo publica, para gravar os
// experimentos (docs/experimentos.md) com o mesmo gravador nos dois simuladores:
//
//   /unity/odom (nav_msgs/Odometry): pose do link "base" no frame "odom" (FLU, z para cima, mundo da
//     Unity convertido com o ROSGeometry: To<FLU>(), sem trocar eixos à mão). Só a pose; twist = 0.
//   /unity/joint_states (sensor_msgs/JointState): nomes e ordem do URDF (MirrorController.Go2JointNames),
//     position = jointPosition[0] * JointSign [rad]. velocity/effort vazios.
//
// Publica a cada quadro (Update) depois que o SimController recebeu o primeiro /joint_commands,
// no máximo a maxRate Hz. O carimbo é o relógio do sistema (SensorStamp), o mesmo do MuJoCo.
// Não mexe no robô: só lê o Transform do link "base" e as posições das juntas.

using System.Collections.Generic;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

public class SimStatePublisher : MonoBehaviour
{
    public string odomTopic = "/unity/odom";
    public string jointStatesTopic = "/unity/joint_states";
    [Tooltip("Taxa máxima de publicação, em Hz (o gravador amostra a 50 Hz).")]
    public float maxRate = 100f;
    public SimController sim;

    public int Published { get; private set; }

    ROSConnection m_Ros;
    OdometryMsg m_Odom;
    JointStateMsg m_Js;
    readonly List<ArticulationBody> m_Bodies = new List<ArticulationBody>();
    float m_Next;

    void Start()
    {
        if (sim == null) sim = FindObjectOfType<SimController>();
        if (sim == null || sim.rootBody == null)
        {
            Debug.LogError("[SimState] SimController/rootBody não encontrado; nada será publicado");
            enabled = false;
            return;
        }
        var names = MirrorController.Go2JointNames;
        foreach (var n in names)
        {
            if (!sim.TryGetJoint(n, out var ab))
            {
                Debug.LogError($"[SimState] junta {n} não mapeada; nada será publicado");
                enabled = false;
                return;
            }
            m_Bodies.Add(ab);
        }
        m_Odom = new OdometryMsg { child_frame_id = "base" };
        m_Js = new JointStateMsg
        {
            name = (string[])names.Clone(),
            position = new double[names.Length],
            velocity = new double[0],
            effort = new double[0],
        };
        m_Ros = ROSConnection.GetOrCreateInstance();
        m_Ros.RegisterPublisher<OdometryMsg>(odomTopic);
        m_Ros.RegisterPublisher<JointStateMsg>(jointStatesTopic);
        Debug.Log($"[SimState] publicando {odomTopic} e {jointStatesTopic}");
    }

    void Update()
    {
        if (sim.CommandsReceived == 0 || Time.realtimeSinceStartup < m_Next) return;
        m_Next = Time.realtimeSinceStartup + 1f / maxRate;

        var tr = sim.rootBody.transform;
        var header = SensorStamp.Header("odom");
        m_Odom.header = header;
        m_Odom.pose.pose = new PoseMsg(tr.position.To<FLU>(), tr.rotation.To<FLU>());
        m_Ros.Publish(odomTopic, m_Odom);

        for (int i = 0; i < m_Bodies.Count; i++)
        {
            var jp = m_Bodies[i].jointPosition;
            m_Js.position[i] = jp.dofCount > 0 ? jp[0] * MirrorController.JointSign : 0.0;
        }
        m_Js.header = SensorStamp.Header("");
        m_Js.header.stamp = header.stamp; // o mesmo instante da /unity/odom
        m_Ros.Publish(jointStatesTopic, m_Js);
        Published++;
    }
}
