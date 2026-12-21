// LIDAR 2D por raycast: publica sensor_msgs/LaserScan em /scan.
//
// - 360 raios num plano horizontal do sensor (1 por grau), ~10 Hz, de angle_min = -π até
//   angle_max = π - incremento (o raio de +π seria o mesmo de -π).
// - Ângulos no padrão do ROS: em torno do z (para cima) do frame do sensor, a partir do x (frente),
//   anti-horário. A direção ROS (cos a, sin a, 0) vira (-sin a, 0, cos a) na Unity (FLU -> RUF) e
//   então é levada ao mundo pelo Transform do sensor (filho do link "base").
// - Sem retorno até range_max = +Inf (REP 117). Colisores do próprio robô (filhos de ignoreRoot)
//   são ignorados.
// - Os raios usam o estado atual da física (Physics.Raycast funciona também sem GPU).

using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

public class LidarScanPublisher : MonoBehaviour
{
    public string topic = "/scan";
    public string frameId = "lidar_frame";
    public int rays = 360;
    [Tooltip("Taxa de publicação, em Hz.")]
    public float rate = 10f;
    public float rangeMin = 0.1f;
    public float rangeMax = 10f;
    [Tooltip("Raiz do robô: colisores dentro dela não contam.")]
    public Transform ignoreRoot;

    public int Published { get; private set; }
    public LaserScanMsg LastScan => m_Msg;

    LaserScanMsg m_Msg;
    ROSConnection m_Ros;
    readonly RaycastHit[] m_Hits = new RaycastHit[16];
    float m_Next;

    public float AngleMin => -Mathf.PI;
    public float AngleIncrement => 2f * Mathf.PI / rays;

    void Start()
    {
        m_Msg = new LaserScanMsg
        {
            angle_min = AngleMin,
            angle_max = AngleMin + (rays - 1) * AngleIncrement,
            angle_increment = AngleIncrement,
            time_increment = 0f,      // todos os raios no mesmo instante
            scan_time = 1f / rate,
            range_min = rangeMin,
            range_max = rangeMax,
            ranges = new float[rays],
            intensities = new float[0],
        };
        m_Ros = ROSConnection.GetOrCreateInstance();
        m_Ros.RegisterPublisher<LaserScanMsg>(topic);
        m_Next = Time.time;
    }

    void LateUpdate()
    {
        if (Time.time < m_Next) return;
        float period = 1f / rate;
        m_Next += period;
        if (m_Next < Time.time) m_Next = Time.time + period;

        Scan(m_Msg.ranges);
        m_Msg.header = SensorStamp.Header(frameId);
        m_Ros.Publish(topic, m_Msg);
        Published++;
    }

    public void Scan(float[] ranges)
    {
        Vector3 origin = transform.position;
        for (int i = 0; i < rays; i++)
        {
            float a = AngleMin + i * AngleIncrement;
            Vector3 dir = transform.TransformDirection(new Vector3(-Mathf.Sin(a), 0f, Mathf.Cos(a)));
            int n = Physics.RaycastNonAlloc(origin, dir, m_Hits, rangeMax, ~0, QueryTriggerInteraction.Ignore);
            float best = float.PositiveInfinity;
            for (int k = 0; k < n; k++)
            {
                var h = m_Hits[k];
                if (ignoreRoot != null && h.transform.IsChildOf(ignoreRoot)) continue;
                if (h.distance >= rangeMin && h.distance < best) best = h.distance;
            }
            ranges[i] = best;
        }
    }
}
