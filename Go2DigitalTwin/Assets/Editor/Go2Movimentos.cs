// Cena Movimentos em modo batch: monta, verifica e testa em Play (docs/movimentos.md).
//
//   unity run <projeto> -- -nographics -executeMethod Go2Movimentos.BuildBatch
//   unity run <projeto> -- -nographics -executeMethod Go2Movimentos.VerifyBatch
//   Unity -batchmode -nographics -projectPath <projeto> -logFile - -executeMethod Go2Movimentos.TestBatch
//         [-movOut <csv>]  (padrão logs/movimentos_unity.csv)
//         [-captureOut <png>]  (só com GPU, sem -nographics: print da cena com o robô em pé)
//
// O TestBatch chama o editor direto (sem "unity run"), porque o "unity run" acrescenta -quit, que
// fecha a Unity antes de o Play começar (mesmo caso do Go2Sim.PlayTestBatch).
//
// BuildBatch: abre a Go2Twin (robô importado), deixa a raiz móvel, acrescenta o MovimentosController,
// a câmera que segue o robô e a interface (Canvas uGUI com um botão por entrada do
// MovimentosCatalogo, ligado ao MovimentosController.Executar) e salva Assets/Scenes/Movimentos.unity.
// Sem ROSConnection, SimController nem MirrorController: roda só com o Play.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using Unity.Robotics.UrdfImporter;
using UnityEditor;
using UnityEditor.Events;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

public static class Go2Movimentos
{
    internal const string ScenePath = "Assets/Scenes/Movimentos.unity";
    const string UrdfPath = "Assets/URDF/go2_description/urdf/go2_description.urdf";
    internal const string Tag = "[Go2Mov]";
    internal const string ButtonPrefix = "Botao_";
    internal const string NotaAproximado =
        "(aproximado) = ângulos de fontes abertas, não do controle oficial da Unitree. Ver docs/movimentos.md.";

    // ---- Montagem ----

    [MenuItem("Go2/Montar cena Movimentos")]
    public static void Build()
    {
        var scene = EditorSceneManager.OpenScene(Go2Importer.ScenePath, OpenSceneMode.Single);
        var robot = scene.GetRootGameObjects().FirstOrDefault(g => g.GetComponent<UrdfRobot>() != null);
        if (robot == null) throw new Exception($"{Tag} Robô (UrdfRobot) não encontrado em {Go2Importer.ScenePath}");
        var baseAB = robot.GetComponentsInChildren<ArticulationBody>(true).FirstOrDefault(a => a.isRoot);
        if (baseAB == null || baseAB.name != "base") throw new Exception($"{Tag} ArticulationBody raiz 'base' não encontrado");
        baseAB.immovable = false;
        var urdfCtrl = robot.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
        if (urdfCtrl != null) urdfCtrl.enabled = false;
        var ground = scene.GetRootGameObjects().FirstOrDefault(g => g.name == "Ground")?.GetComponent<Collider>();
        if (ground == null) throw new Exception($"{Tag} Chão 'Ground' com colisor não encontrado");

        var go = new GameObject("Movimentos");
        var ctrl = go.AddComponent<MovimentosController>();
        ctrl.rootBody = baseAB;
        ctrl.ground = ground;
        ctrl.BuildJointMap();
        Debug.Log($"{Tag} Juntas mapeadas ({ctrl.MappedJointNames.Count}): {string.Join(", ", ctrl.MappedJointNames)}");

        var cam = Camera.main;
        if (cam == null) throw new Exception($"{Tag} Main Camera não encontrada");
        var follow = cam.gameObject.AddComponent<MirrorCameraFollow>();
        follow.target = baseAB.transform;
        cam.transform.position = baseAB.transform.position + follow.offset;
        cam.transform.LookAt(baseAB.transform.position);

        BuildUI(ctrl, cam);

        if (!EditorSceneManager.SaveScene(scene, ScenePath))
            throw new Exception($"{Tag} Falha ao salvar {ScenePath}");
        if (!EditorBuildSettings.scenes.Any(s => s.path == ScenePath))
            EditorBuildSettings.scenes = EditorBuildSettings.scenes
                .Append(new EditorBuildSettingsScene(ScenePath, true)).ToArray();
        AssetDatabase.SaveAssets();
        Debug.Log($"{Tag} Cena salva em {ScenePath}; botões: " +
                  string.Join(", ", MovimentosCatalogo.Todos.Select(m => m.Rotulo)));
    }

    static void BuildUI(MovimentosController ctrl, Camera cam)
    {
        var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");

        var canvasGo = new GameObject("Interface", typeof(RectTransform), typeof(Canvas), typeof(CanvasScaler), typeof(GraphicRaycaster));
        var canvas = canvasGo.GetComponent<Canvas>();
        canvas.renderMode = RenderMode.ScreenSpaceCamera;  // entra no render da câmera (print em batch)
        canvas.worldCamera = cam;
        canvas.planeDistance = 0.5f;
        var scaler = canvasGo.GetComponent<CanvasScaler>();
        scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
        scaler.referenceResolution = new Vector2(1280, 720);
        scaler.matchWidthOrHeight = 0.5f;

        var panel = NewUI("Painel", canvasGo.transform);
        var prt = panel.GetComponent<RectTransform>();
        prt.anchorMin = prt.anchorMax = prt.pivot = new Vector2(0f, 1f);
        prt.anchoredPosition = new Vector2(16f, -16f);
        prt.sizeDelta = new Vector2(320f, 0f);
        panel.AddComponent<Image>().color = new Color(0f, 0f, 0f, 0.65f);
        var layout = panel.AddComponent<VerticalLayoutGroup>();
        layout.padding = new RectOffset(12, 12, 12, 12);
        layout.spacing = 8f;
        layout.childControlWidth = layout.childControlHeight = true;
        layout.childForceExpandWidth = true;
        layout.childForceExpandHeight = false;
        panel.AddComponent<ContentSizeFitter>().verticalFit = ContentSizeFitter.FitMode.PreferredSize;

        NewText("Titulo", panel.transform, font, "Movimentos do Go2", 22, FontStyle.Bold, Color.white, TextAnchor.MiddleLeft);
        foreach (var m in MovimentosCatalogo.Todos)
        {
            var b = NewUI(ButtonPrefix + m.nome, panel.transform);
            var img = b.AddComponent<Image>();
            img.color = Color.white;
            var btn = b.AddComponent<Button>();
            btn.targetGraphic = img;
            b.AddComponent<LayoutElement>().preferredHeight = 40f;
            var label = NewText("Texto", b.transform, font, m.Rotulo, 18, FontStyle.Normal, new Color(0.1f, 0.1f, 0.1f), TextAnchor.MiddleCenter);
            var lrt = label.GetComponent<RectTransform>();
            lrt.anchorMin = Vector2.zero; lrt.anchorMax = Vector2.one; lrt.offsetMin = lrt.offsetMax = Vector2.zero;
            UnityEventTools.AddStringPersistentListener(btn.onClick, ctrl.Executar, m.nome);
        }
        ctrl.statusText = NewText("Estado", panel.transform, font, "Aperte Play", 15, FontStyle.Normal, Color.white, TextAnchor.UpperLeft);
        ctrl.statusText.gameObject.AddComponent<LayoutElement>().preferredHeight = 40f;
        NewText("Nota", panel.transform, font, NotaAproximado, 12, FontStyle.Italic, new Color(0.85f, 0.85f, 0.85f), TextAnchor.UpperLeft);

        new GameObject("EventSystem", typeof(EventSystem), typeof(StandaloneInputModule));
    }

    static GameObject NewUI(string name, Transform parent)
    {
        var g = new GameObject(name, typeof(RectTransform));
        g.transform.SetParent(parent, false);
        return g;
    }

    static Text NewText(string name, Transform parent, Font font, string text, int size, FontStyle style, Color color, TextAnchor anchor)
    {
        var t = NewUI(name, parent).AddComponent<Text>();
        t.font = font;
        t.text = text;
        t.fontSize = size;
        t.fontStyle = style;
        t.color = color;
        t.alignment = anchor;
        t.horizontalOverflow = HorizontalWrapMode.Wrap;
        t.verticalOverflow = VerticalWrapMode.Overflow;
        return t;
    }

    // ---- Verificação ----

    // Limites (rad) das 12 juntas, lidos do URDF.
    internal static Dictionary<string, Vector2> UrdfLimits()
    {
        var doc = XDocument.Load(UrdfPath);
        var lim = new Dictionary<string, Vector2>();
        foreach (var j in doc.Descendants("joint"))
        {
            string n = (string)j.Attribute("name");
            var l = j.Element("limit");
            if (Array.IndexOf(MirrorController.Go2JointNames, n) < 0 || l == null) continue;
            lim[n] = new Vector2(float.Parse((string)l.Attribute("lower"), CultureInfo.InvariantCulture),
                                 float.Parse((string)l.Attribute("upper"), CultureInfo.InvariantCulture));
        }
        return lim;
    }

    public static void Verify()
    {
        var problems = new List<string>();
        void Check(bool ok, string msg) { if (!ok) problems.Add(msg); }

        var lim = UrdfLimits();
        var names = MirrorController.Go2JointNames;
        Check(lim.Count == 12, $"{lim.Count} limites no URDF (esperado 12)");

        // Catálogo: nomes únicos, poses com 12 valores dentro dos limites do URDF, fonte citada.
        var cat = MovimentosCatalogo.Todos;
        Check(cat.Select(m => m.nome).Distinct().Count() == cat.Length, "nomes repetidos no catálogo");
        foreach (var name in new[] { "Levantar", "Deitar", "Parar" })
            Check(MovimentosCatalogo.Buscar(name) != null, $"movimento {name} fora do catálogo");
        foreach (var m in cat)
        {
            Check(!string.IsNullOrWhiteSpace(m.nome) && !string.IsNullOrWhiteSpace(m.fonte), $"{m.nome}: sem nome ou fonte");
            Check(m.parar == (m.quadros.Length == 0), $"{m.nome}: parar={m.parar} com {m.quadros.Length} quadros");
            foreach (var k in m.quadros)
            {
                Check(k.duracao > 0f && k.q != null && k.q.Length == 12, $"{m.nome}: quadro inválido");
                if (k.q == null || k.q.Length != 12) continue;
                for (int i = 0; i < 12; i++)
                    if (lim.TryGetValue(names[i], out var l))
                        Check(k.q[i] >= l.x && k.q[i] <= l.y, $"{m.nome}: {names[i]}={k.q[i]} fora de [{l.x}, {l.y}]");
            }
        }

        Check(File.Exists(ScenePath), $"cena {ScenePath} não existe");
        if (!File.Exists(ScenePath)) throw new Exception($"{Tag} {string.Join("; ", problems)}");
        var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        var all = scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)).ToArray();
        int missing = all.Sum(t => GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject));
        Check(missing == 0, $"{missing} scripts ausentes");
        int nulls = all.Select(t => t.GetComponent<MeshFilter>()).Count(f => f != null && f.sharedMesh == null);
        Check(nulls == 0, $"{nulls} malhas nulas");

        // Sem ROS: nenhum componente do ROS-TCP-Connector, SimController ou MirrorController.
        var comps = all.SelectMany(t => t.GetComponents<Component>()).Where(c => c != null).ToArray();
        var ros = comps.Where(c => (c.GetType().Namespace ?? "").StartsWith("Unity.Robotics.ROSTCPConnector")
                                   || c is SimController || c is MirrorController).ToArray();
        Check(ros.Length == 0, $"componentes de ROS na cena: {string.Join(", ", ros.Select(c => c.GetType().Name))}");

        var ctrls = comps.OfType<MovimentosController>().ToArray();
        Check(ctrls.Length == 1, $"{ctrls.Length} MovimentosController (esperado 1)");
        var ctrl = ctrls.FirstOrDefault();
        if (ctrl != null)
        {
            Check(ctrl.rootBody != null && ctrl.rootBody.name == "base" && ctrl.rootBody.isRoot, "rootBody não é o link 'base'");
            Check(ctrl.rootBody != null && !ctrl.rootBody.immovable, "raiz immovable");
            Check(ctrl.ground != null, "sem chão");
            Check(ctrl.statusText != null, "sem texto de estado");
            var urdfCtrl = ctrl.rootBody != null ? ctrl.rootBody.transform.root.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>() : null;
            Check(urdfCtrl == null || !urdfCtrl.enabled, "Controller do URDF Importer ativo");
            var faltando = names.Except(ctrl.MappedJointNames).ToArray();
            Check(faltando.Length == 0 && ctrl.MappedJointNames.Count == 12, $"juntas não mapeadas: {string.Join(",", faltando)}");
            foreach (var n in names)
            {
                if (!ctrl.TryGetJoint(n, out var ab) || ab.jointType != ArticulationJointType.RevoluteJoint)
                { problems.Add($"junta {n} sem ArticulationBody revoluto"); continue; }
                Check(ab.twistLock == ArticulationDofLock.LimitedMotion, $"{n}: twistLock {ab.twistLock}");
                if (!lim.TryGetValue(n, out var l)) continue;
                var d = ab.xDrive;
                Check(Mathf.Abs(d.lowerLimit - l.x * Mathf.Rad2Deg) < 0.01f && Mathf.Abs(d.upperLimit - l.y * Mathf.Rad2Deg) < 0.01f,
                      $"{n}: limites do drive [{d.lowerLimit:F3}, {d.upperLimit:F3}]° != URDF [{l.x * Mathf.Rad2Deg:F3}, {l.y * Mathf.Rad2Deg:F3}]°");
            }

            // Um botão por movimento, ligado ao Executar(nome), com o rótulo (aproximado) quando couber.
            foreach (var m in cat)
            {
                var b = all.FirstOrDefault(t => t.name == ButtonPrefix + m.nome)?.GetComponent<Button>();
                if (b == null) { problems.Add($"botão {ButtonPrefix}{m.nome} ausente (regere a cena com BuildBatch)"); continue; }
                var calls = new SerializedObject(b).FindProperty("m_OnClick.m_PersistentCalls.m_Calls");
                bool ok = false;
                for (int i = 0; i < calls.arraySize; i++)
                {
                    var c = calls.GetArrayElementAtIndex(i);
                    ok |= c.FindPropertyRelative("m_Target").objectReferenceValue == ctrl &&
                          c.FindPropertyRelative("m_MethodName").stringValue == nameof(MovimentosController.Executar) &&
                          c.FindPropertyRelative("m_Arguments.m_StringArgument").stringValue == m.nome;
                }
                Check(ok, $"botão {m.nome} não chama Executar(\"{m.nome}\")");
                var label = b.GetComponentInChildren<Text>(true);
                Check(label != null && label.text == m.Rotulo, $"botão {m.nome} com rótulo '{label?.text}' (esperado '{m.Rotulo}')");
            }
            int nButtons = all.Count(t => t.name.StartsWith(ButtonPrefix) && t.GetComponent<Button>() != null);
            Check(nButtons == cat.Length, $"{nButtons} botões para {cat.Length} movimentos (regere a cena)");
        }
        Check(comps.OfType<EventSystem>().Count() == 1, "EventSystem ausente ou repetido");
        var canvases = comps.OfType<Canvas>().ToArray();
        Check(canvases.Length == 1 && canvases[0].worldCamera != null, "Canvas ausente ou sem câmera");

        try { SimPhysicsConfig.Load(Path.Combine(Application.dataPath, "StreamingAssets", SimPhysicsConfig.FileName)); }
        catch (Exception e) { problems.Add(e.Message); }
        Check(EditorBuildSettings.scenes.Any(s => s.path == ScenePath && s.enabled), "Movimentos fora do Build Settings");

        if (problems.Count > 0) throw new Exception($"{Tag} Cena Movimentos com problemas: {string.Join("; ", problems)}");
        Debug.Log($"{Tag} Verificação Movimentos OK: {all.Length} objetos, {cat.Length} movimentos " +
                  $"({string.Join(", ", cat.Select(m => m.Rotulo))}), juntas com limites do URDF, sem ROS");
    }

    // ---- Pontos de entrada para -executeMethod ----

    public static void BuildBatch() => Go2Importer.Run(Build);

    public static void VerifyBatch() => Go2Importer.Run(Verify);

    public static void TestBatch() => Go2MovimentosPlay.Begin();
}

// A cena Movimentos não usa VR. Sem isto, todo Play no Linux tenta iniciar o OpenXR (Initialize XR
// on Startup, ligado para a cena VR) e o Console mostra o erro "The only standalone targets
// supported are Windows x64 and OSX with OpenXR" (ver docs/vr.md, Limitações). No Play da
// Movimentos, desliga o InitManagerOnStart da configuração Standalone só em memória (sem salvar o
// asset) e o religa ao voltar ao modo de edição. As outras cenas, a VR inclusive, não mudam.
[InitializeOnLoad]
static class Go2MovimentosSemXR
{
    const string Key = "Go2MovimentosSemXR.restore";

    static Go2MovimentosSemXR() => EditorApplication.playModeStateChanged += OnPlayMode;

    static UnityEngine.XR.Management.XRGeneralSettings Standalone()
    {
        EditorBuildSettings.TryGetConfigObject(UnityEngine.XR.Management.XRGeneralSettings.k_SettingsKey,
            out UnityEditor.XR.Management.XRGeneralSettingsPerBuildTarget perTarget);
        return perTarget != null ? perTarget.SettingsForBuildTarget(BuildTargetGroup.Standalone) : null;
    }

    static void OnPlayMode(PlayModeStateChange state)
    {
        if (state == PlayModeStateChange.ExitingEditMode &&
            UnityEngine.SceneManagement.SceneManager.GetActiveScene().path == Go2Movimentos.ScenePath)
        {
            var s = Standalone();
            if (s == null || !s.InitManagerOnStart) return;
            s.InitManagerOnStart = false;
            SessionState.SetBool(Key, true);
            Debug.Log($"{Go2Movimentos.Tag} Cena sem VR: XR não é iniciado neste Play");
        }
        else if (state == PlayModeStateChange.EnteredEditMode && SessionState.GetBool(Key, false))
        {
            var s = Standalone();
            // Só religa se continuar desligado (não passa por cima de uma escolha feita durante o Play).
            if (s != null && !s.InitManagerOnStart) s.InitManagerOnStart = true;
            SessionState.EraseBool(Key);
        }
    }
}

// Teste em Play: clica nos botões (Button.onClick, o mesmo caminho do clique do mouse) alternando
// Levantar, Parar e Deitar 5 vezes (Parar no meio do Levantar, em pé e no meio do Deitar) e confere
// alturas, travamento, chão, limites e o Console.
// Sobrevive ao domain reload da entrada em Play via SessionState.
[InitializeOnLoad]
static class Go2MovimentosPlay
{
    const string KeyActive = "Go2MovimentosPlay.active";
    const string KeyRequested = "Go2MovimentosPlay.requested";
    const string Tag = Go2Movimentos.Tag;
    const int Ciclos = 5;
    // Critérios (m, graus, rad).
    const float EmPeMin = 0.28f, EmPeMax = 0.32f, DeitadoMin = 0.09f, DeitadoMax = 0.12f;   // DeitadoMax < MovimentosController.alturaInicial
    const float HoldTol = 0.005f;      // depois do Parar e do assentamento, a altura não pode mudar mais que isto
    const float Assentar = 0.5f;       // s depois do Parar para o embalo acabar antes de medir
    const float JanelaParar = 1.0f;    // s em que a altura tem de ficar parada
    const float PenetracaoTol = 0.002f; // folga negativa tolerada (contato do PhysX)
    const float LimiteTol = 0.001f;     // rad além do limite do URDF
    const float TiltMax = 10f;

    class Passo
    {
        public string botao, rotulo;
        public float espera;                         // s de física depois do clique
        public float assentar = -1f;                 // >= 0: guarda a altura de referência neste tempo
        public Action<MovimentosController> check;   // roda ao fim da espera
    }

    static double s_PlayStart = -1;
    static int s_Index = -1;
    static float s_Next, s_ZRef, s_TRef, s_NextRow;
    static bool s_RefOk;
    const float RowPeriod = 0.05f;   // CSV a 20 Hz de tempo físico (o Tick roda muitas vezes por passo)
    static float[] s_AlvosClick;
    static List<Passo> s_Passos;
    static readonly List<string> s_Failures = new List<string>();
    static readonly List<string> s_Rows = new List<string>();
    static readonly List<string> s_Console = new List<string>();
    static readonly Dictionary<string, int> s_Cliques = new Dictionary<string, int>();
    static readonly List<string> s_Resumo = new List<string>();
    static string s_Capture;
    static int s_CaptureState;   // 0 nada, 1 pedir, 2 câmera no RT, 3 feito
    static RenderTexture s_Rt;

    static Go2MovimentosPlay()
    {
        if (!SessionState.GetBool(KeyActive, false)) return;
        EditorApplication.update += Tick;
        Application.logMessageReceived += OnLog;
    }

    public static void Begin()
    {
        try
        {
            EditorSceneManager.OpenScene(Go2Movimentos.ScenePath, OpenSceneMode.Single);
            SessionState.SetBool(KeyActive, true);
            SessionState.SetFloat(KeyRequested, (float)EditorApplication.timeSinceStartup);
            EditorApplication.update += Tick;
            Application.logMessageReceived += OnLog;
            Debug.Log($"{Tag} Entrando em Play");
            EditorApplication.isPlaying = true;
        }
        catch (Exception e)
        {
            Debug.LogError($"{Tag} FALHA: {e}");
            EditorApplication.Exit(1);
        }
    }

    // Erros e avisos do Console (critério: nenhum). Os estáticos zeram no domain reload da entrada em
    // Play; o construtor estático volta a escutar antes da cena carregar, então conta desde ali.
    static void OnLog(string msg, string stack, LogType type)
    {
        if (type == LogType.Log || msg.StartsWith(Tag)) return;
        s_Console.Add($"{type}: {msg}");
    }

    static List<Passo> MontarPassos()
    {
        var p = new List<Passo>();
        float tLev = MovimentosCatalogo.Buscar("Levantar").DuracaoTotal + 1.5f;
        float tDei = MovimentosCatalogo.Buscar("Deitar").DuracaoTotal + 1.5f;
        p.Add(new Passo { rotulo = "inicial", espera = 1.0f, check = c => Faixa(c, "pose inicial deitado", DeitadoMin, DeitadoMax) });
        for (int i = 1; i <= Ciclos; i++)
        {
            int k = i;
            p.Add(new Passo { botao = "Levantar", rotulo = $"ciclo {k} (interrompido)", espera = 0.75f });
            p.Add(Parar($"ciclo {k} Parar no meio do Levantar", DeitadoMax, EmPeMin));
            p.Add(new Passo { botao = "Levantar", rotulo = $"ciclo {k}", espera = tLev, check = c => Faixa(c, $"ciclo {k} Levantar", EmPeMin, EmPeMax) });
            p.Add(Parar($"ciclo {k} Parar em pé", EmPeMin, EmPeMax));
            p.Add(new Passo { botao = "Deitar", rotulo = $"ciclo {k} (interrompido)", espera = 0.75f });
            p.Add(Parar($"ciclo {k} Parar no meio do Deitar", DeitadoMax, EmPeMin));
            p.Add(new Passo { botao = "Deitar", rotulo = $"ciclo {k}", espera = tDei, check = c => Faixa(c, $"ciclo {k} Deitar", DeitadoMin, DeitadoMax) });
        }
        return p;
    }

    static Passo Parar(string what, float lo, float hi) => new Passo
    {
        botao = "Parar", rotulo = what, espera = Assentar + JanelaParar, assentar = Assentar,
        check = c => Travado(c, what, lo, hi),
    };

    static void Faixa(MovimentosController c, string what, float lo, float hi)
    {
        float z = c.BodyHeight;
        s_Resumo.Add(string.Format(CultureInfo.InvariantCulture, "{0}: z={1:F3} m", what, z));
        if (z < lo || z > hi) s_Failures.Add(string.Format(CultureInfo.InvariantCulture, "{0}: z={1:F3} m fora de [{2}, {3}]", what, z, lo, hi));
        if (c.EmMovimento) s_Failures.Add($"{what}: movimento não terminou");
    }

    // Parar: os alvos não mudam desde o clique e, passado o assentamento, a altura fica parada.
    static void Travado(MovimentosController c, string what, float lo, float hi)
    {
        if (!s_RefOk) { s_Failures.Add($"{what}: altura de referência não foi medida"); return; }
        float z = c.BodyHeight, dz = z - s_ZRef;
        var alvos = c.Alvos;
        float dAlvo = alvos.Select((a, i) => Mathf.Abs(a - s_AlvosClick[i])).Max();
        s_Resumo.Add(string.Format(CultureInfo.InvariantCulture, "{0}: z {1:F3} -> {2:F3} m em {3:F1} s depois de assentar (dz={4:F4}), alvos mudaram {5:F6} rad", what, s_ZRef, z, Time.time - s_TRef, dz, dAlvo));
        if (Mathf.Abs(dz) > HoldTol) s_Failures.Add(string.Format(CultureInfo.InvariantCulture, "{0}: altura mudou {1:F4} m (> {2})", what, dz, HoldTol));
        if (dAlvo > 0f) s_Failures.Add($"{what}: alvos mudaram {dAlvo} rad depois do Parar");
        if (z < lo || z > hi) s_Failures.Add(string.Format(CultureInfo.InvariantCulture, "{0}: z={1:F3} m fora de [{2}, {3}]", what, z, lo, hi));
        if (c.EmMovimento) s_Failures.Add($"{what}: ainda em movimento depois do Parar");
    }

    static void Tick()
    {
        double now = EditorApplication.timeSinceStartup;
        if (!EditorApplication.isPlaying)
        {
            if (now - SessionState.GetFloat(KeyRequested, (float)now) > 120) Finish("não entrou em Play em 120 s");
            return;
        }
        var c = UnityEngine.Object.FindObjectOfType<MovimentosController>();
        if (s_PlayStart < 0)
        {
            s_PlayStart = now;
            Application.targetFrameRate = 60;
            s_Capture = Go2Importer.Arg("-captureOut");
            Debug.Log($"{Tag} Em Play (gráficos: {SystemInfo.graphicsDeviceType})");
            return; // deixa Awake/Start rodarem
        }
        try
        {
            if (c == null || !c.IsReady)
            {
                if (now - s_PlayStart > 30) Finish("MovimentosController não ficou pronto em 30 s");
                return;
            }
            if (s_Passos == null) { s_Passos = MontarPassos(); s_Next = Time.time; }
            if (now - s_PlayStart > 600) { Finish("teste passou de 600 s"); return; }
            if (Time.time >= s_NextRow)
            {
                s_NextRow = Time.time + RowPeriod;
                s_Rows.Add(string.Format(CultureInfo.InvariantCulture, "{0:F3},{1},{2:F4},{3:F2},{4}",
                    Time.time, s_Index >= 0 ? s_Passos[s_Index].botao ?? "inicial" : "inicial", c.BodyHeight, c.TiltDeg,
                    string.Join(",", c.Alvos.Select(a => a.ToString("F4", CultureInfo.InvariantCulture)))));
            }
            Capture(c);
            if (s_Index >= 0 && !s_RefOk && s_Passos[s_Index].assentar >= 0f && Time.time >= s_Next - s_Passos[s_Index].espera + s_Passos[s_Index].assentar)
            { s_ZRef = c.BodyHeight; s_TRef = Time.time; s_RefOk = true; }
            if (Time.time < s_Next) return;

            if (s_Index >= 0) s_Passos[s_Index].check?.Invoke(c);
            if (s_Index == 0)
            {
                Debug.Log($"{Tag} Medidas no pouso inicial (Play até o 1o clique): {Stats(c)}");
                CheckStats(c, "pouso inicial");
                c.ResetStats();
            }
            if (s_Index == 3 && !string.IsNullOrEmpty(s_Capture) && s_CaptureState == 0) s_CaptureState = 1;
            s_Index++;
            if (s_Index >= s_Passos.Count) { FinishTest(c); return; }
            var p = s_Passos[s_Index];
            s_RefOk = false;
            s_AlvosClick = c.Alvos;
            if (p.botao != null) Clicar(p.botao);
            s_Next = Time.time + p.espera;
        }
        catch (Exception e) { Finish(e.ToString()); }
    }

    static void Clicar(string nome)
    {
        var b = GameObject.Find(Go2Movimentos.ButtonPrefix + nome)?.GetComponent<Button>();
        if (b == null) throw new Exception($"botão {nome} não encontrado");
        b.onClick.Invoke();
        s_Cliques[nome] = s_Cliques.TryGetValue(nome, out var n) ? n + 1 : 1;
    }

    // Print com o robô em pé (depois do 1o Levantar). Precisa de GPU (sem -nographics).
    static void Capture(MovimentosController c)
    {
        if (s_CaptureState == 1)
        {
            if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
            { Debug.Log($"{Tag} Sem GPU (-nographics): print pulado"); s_CaptureState = 3; return; }
            s_Rt = new RenderTexture(1600, 900, 24, RenderTextureFormat.ARGB32) { antiAliasing = 4 };
            Camera.main.targetTexture = s_Rt;   // um quadro antes, para o Canvas se ajustar ao tamanho
            s_CaptureState = 2;
        }
        else if (s_CaptureState == 2)
        {
            var cam = Camera.main;
            Canvas.ForceUpdateCanvases();
            cam.Render();
            RenderTexture.active = s_Rt;
            var tex = new Texture2D(s_Rt.width, s_Rt.height, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, s_Rt.width, s_Rt.height), 0, 0);
            tex.Apply();
            RenderTexture.active = null;
            cam.targetTexture = null;
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(s_Capture)));
            File.WriteAllBytes(s_Capture, tex.EncodeToPNG());
            UnityEngine.Object.DestroyImmediate(tex);
            s_Rt.Release();
            Debug.Log($"{Tag} Print salvo em {s_Capture} (z={c.BodyHeight:F3} m)");
            s_CaptureState = 3;
        }
    }

    static string Stats(MovimentosController c) => string.Format(CultureInfo.InvariantCulture,
        "z mínimo do corpo={0:F3} m | menor folga pé-chão={1:F4} m | menor folga dos outros colisores={2:F4} m | " +
        "inclinação máx={3:F1}° | junta mais perto do limite: {4} com folga {5:F4} rad | maior excesso além do limite={6:F4} rad " +
        "(pior pé em t={7:F3} s, pior limite em t={8:F3} s)",
        c.MinBodyHeight, c.MinFootGap, c.MinOtherGap, c.MaxTiltDeg, c.MinLimitJoint, c.MinLimitMargin, c.MaxLimitExcess,
        c.MinFootGapTime, c.MaxLimitExcessTime);

    static void CheckStats(MovimentosController c, string fase)
    {
        if (c.MinBodyHeight <= 0f) s_Failures.Add($"{fase}: corpo atravessou o chão (z mínimo {c.MinBodyHeight:F3} m)");
        if (c.MinFootGap < -PenetracaoTol) s_Failures.Add($"{fase}: pé penetrou o chão {-c.MinFootGap:F4} m");
        if (c.MinOtherGap < -PenetracaoTol) s_Failures.Add($"{fase}: colisor do robô penetrou o chão {-c.MinOtherGap:F4} m");
        if (c.MaxLimitExcess > LimiteTol) s_Failures.Add($"{fase}: {c.MinLimitJoint} além do limite do URDF: {c.MaxLimitExcess:F4} rad");
        if (c.MaxTiltDeg > TiltMax) s_Failures.Add($"{fase}: inclinou {c.MaxTiltDeg:F1}° (> {TiltMax})");
    }

    static void FinishTest(MovimentosController c)
    {
        foreach (var r in s_Resumo) Debug.Log($"{Tag} {r}");
        Debug.Log($"{Tag} Medidas durante os movimentos (depois do pouso inicial): {Stats(c)}");
        Debug.Log($"{Tag} Cliques: {string.Join(", ", s_Cliques.Select(kv => $"{kv.Key}={kv.Value}"))}; tempo físico {Time.time:F1} s");
        CheckStats(c, "movimentos");
        foreach (var n in new[] { "Levantar", "Deitar", "Parar" })
            if (!s_Cliques.TryGetValue(n, out var k) || k < Ciclos) s_Failures.Add($"{n} clicado {k} vezes (< {Ciclos})");
        if (s_Console.Count > 0) s_Failures.Add($"{s_Console.Count} erros/avisos no Console: {string.Join(" | ", s_Console.Take(5))}");
        else Debug.Log($"{Tag} Console: 0 erros e 0 avisos desde a entrada em Play");

        string csv = Go2Importer.Arg("-movOut") ?? Go2Sim.RepoPath("logs/movimentos_unity.csv");
        Directory.CreateDirectory(Path.GetDirectoryName(csv));
        File.WriteAllText(csv, "t,ultimo_botao,body_height,tilt_deg," + string.Join(",", MirrorController.Go2JointNames.Select(n => n + "_alvo")) +
                               "\n" + string.Join("\n", s_Rows) + "\n");
        Debug.Log($"{Tag} Amostras em {csv} ({s_Rows.Count} linhas)");
        if (!string.IsNullOrEmpty(s_Capture) && s_CaptureState != 3) s_Failures.Add("print não foi salvo");
        Finish(null);
    }

    static void Finish(string error)
    {
        EditorApplication.update -= Tick;
        Application.logMessageReceived -= OnLog;
        SessionState.EraseBool(KeyActive);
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
