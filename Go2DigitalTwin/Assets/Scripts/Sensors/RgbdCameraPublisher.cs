// Câmera RGB-D do Go2: publica cor e profundidade no ROS 2 via ROS-TCP-Connector.
//
//   /camera/color/image_raw  sensor_msgs/Image  rgb8   320x240
//   /camera/depth/image_raw  sensor_msgs/Image  32FC1  320x240, profundidade em metros
//
// - A câmera fica num GameObject filho do link "base" (montado pelo Go2Sensors no editor) e fica
//   desligada: renderiza só quando publica (Camera.Render manual, ~10 Hz), em vez de todo quadro.
// - Profundidade: segunda renderização da mesma câmera com o shader de substituição
//   Hidden/Go2/DepthMeters, que grava a distância ao longo do eixo óptico (z da câmera, em metros)
//   numa RenderTexture RFloat. Sem retorno (céu, além do far) = 0, a convenção usual de
//   profundidade em ROS para "sem dado". Cor e profundidade saem da mesma câmera, então ficam
//   alinhadas e usam o mesmo frame_id e o mesmo stamp.
// - Linhas: o ReadPixels da Unity começa embaixo; a imagem ROS começa em cima. As linhas são
//   invertidas na cópia.
// - frame_id: frame óptico (z para frente, x para a direita, y para baixo), REP 103.
// - Sem GPU (-nographics) não há renderização: o componente avisa e não publica.

using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.Rendering;

[RequireComponent(typeof(Camera))]
public class RgbdCameraPublisher : MonoBehaviour
{
    public string colorTopic = "/camera/color/image_raw";
    public string depthTopic = "/camera/depth/image_raw";
    public string frameId = "camera_optical_frame";
    public int width = 320;
    public int height = 240;
    [Tooltip("Taxa de publicação, em Hz.")]
    public float rate = 10f;
    [Tooltip("Shader Hidden/Go2/DepthMeters (profundidade em metros).")]
    public Shader depthShader;

    public int Published { get; private set; }
    public byte[] LastColor => m_Color;   // rgb8, linha 0 em cima
    public float[] LastDepth => m_Depth;  // metros, linha 0 em cima

    Camera m_Cam;
    RenderTexture m_ColorRT, m_DepthRT;
    Texture2D m_ColorTex, m_DepthTex;
    byte[] m_Color;
    float[] m_Depth;
    ImageMsg m_ColorMsg, m_DepthMsg;
    ROSConnection m_Ros;
    float m_Next;
    bool m_Disabled;

    void Start()
    {
        m_Cam = GetComponent<Camera>();
        m_Cam.enabled = false;
        if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null || depthShader == null)
        {
            Debug.LogWarning($"[Go2Sensors] Câmera RGB-D desligada: " +
                             (depthShader == null ? "sem shader de profundidade" : "sem GPU (-nographics)"));
            m_Disabled = true;
            return;
        }
        m_ColorRT = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
        m_DepthRT = new RenderTexture(width, height, 24, RenderTextureFormat.RFloat);
        m_ColorTex = new Texture2D(width, height, TextureFormat.RGB24, false);
        m_DepthTex = new Texture2D(width, height, TextureFormat.RFloat, false);
        m_Color = new byte[width * height * 3];
        m_Depth = new float[width * height];
        m_ColorMsg = new ImageMsg { height = (uint)height, width = (uint)width, encoding = "rgb8",
                                    is_bigendian = 0, step = (uint)(width * 3), data = new byte[width * height * 3] };
        m_DepthMsg = new ImageMsg { height = (uint)height, width = (uint)width, encoding = "32FC1",
                                    is_bigendian = 0, step = (uint)(width * 4), data = new byte[width * height * 4] };
        m_Ros = ROSConnection.GetOrCreateInstance();
        m_Ros.RegisterPublisher<ImageMsg>(colorTopic);
        m_Ros.RegisterPublisher<ImageMsg>(depthTopic);
        m_Next = Time.time;
    }

    void LateUpdate()
    {
        if (m_Disabled || Time.time < m_Next) return;
        float period = 1f / rate;
        m_Next += period;
        if (m_Next < Time.time) m_Next = Time.time + period; // atrasou: não acumula rajadas

        Capture();
        var header = SensorStamp.Header(frameId);
        m_ColorMsg.header = header;
        m_DepthMsg.header = header;
        System.Buffer.BlockCopy(m_Color, 0, m_ColorMsg.data, 0, m_Color.Length);
        System.Buffer.BlockCopy(m_Depth, 0, m_DepthMsg.data, 0, m_DepthMsg.data.Length); // float32 little-endian
        m_Ros.Publish(colorTopic, m_ColorMsg);
        m_Ros.Publish(depthTopic, m_DepthMsg);
        Published++;
    }

    // Renderiza cor e profundidade e copia para m_Color / m_Depth (linha 0 em cima).
    public void Capture()
    {
        var prevActive = RenderTexture.active;

        m_Cam.targetTexture = m_ColorRT;
        m_Cam.Render();
        RenderTexture.active = m_ColorRT;
        m_ColorTex.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
        var rgb = m_ColorTex.GetRawTextureData<byte>();
        int rowC = width * 3;
        for (int y = 0; y < height; y++)
            Unity.Collections.NativeArray<byte>.Copy(rgb, (height - 1 - y) * rowC, m_Color, y * rowC, rowC);

        var flags = m_Cam.clearFlags;
        var bg = m_Cam.backgroundColor;
        m_Cam.clearFlags = CameraClearFlags.SolidColor;
        m_Cam.backgroundColor = Color.clear; // sem retorno = 0 m
        m_Cam.targetTexture = m_DepthRT;
        m_Cam.RenderWithShader(depthShader, "");
        m_Cam.clearFlags = flags;
        m_Cam.backgroundColor = bg;
        RenderTexture.active = m_DepthRT;
        m_DepthTex.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
        var d = m_DepthTex.GetRawTextureData<float>();
        for (int y = 0; y < height; y++)
            Unity.Collections.NativeArray<float>.Copy(d, (height - 1 - y) * width, m_Depth, y * width, width);

        m_Cam.targetTexture = null;
        RenderTexture.active = prevActive;
    }

    void OnDestroy()
    {
        if (m_ColorRT != null) { m_ColorRT.Release(); Destroy(m_ColorRT); }
        if (m_DepthRT != null) { m_DepthRT.Release(); Destroy(m_DepthRT); }
        if (m_ColorTex != null) Destroy(m_ColorTex);
        if (m_DepthTex != null) Destroy(m_DepthTex);
    }
}
