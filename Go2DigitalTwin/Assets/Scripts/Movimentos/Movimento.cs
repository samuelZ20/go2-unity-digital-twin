// Catálogo dos movimentos da cena Movimentos (docs/movimentos.md).
//
// Cada movimento é uma entrada: nome (texto do botão), quadros (poses-alvo em sequência, cada uma
// alcançada em "duracao" segundos a partir da anterior, com interpolação suave), aproximado
// (sim/não) e a fonte dos ângulos. Para um movimento novo, acrescente uma entrada em Todos e regere
// a cena (Go2Movimentos.BuildBatch): o botão é criado a partir desta lista.
//
// Poses: 12 ângulos em rad na ordem de MirrorController.Go2JointNames (FL, FR, RL, RR; hip, thigh,
// calf), a mesma convenção do URDF e do /joint_states. Os alvos são limitados aos limites do URDF
// (lidos do xDrive de cada junta) pelo MovimentosController.

using System;

[Serializable]
public class Quadro
{
    public float duracao;   // s para chegar nesta pose a partir da anterior
    public float[] q;       // 12 alvos em rad, ordem de MirrorController.Go2JointNames

    public Quadro(float duracao, float[] q) { this.duracao = duracao; this.q = q; }
}

[Serializable]
public class Movimento
{
    public string nome;
    public string descricao;
    public bool aproximado;     // true: ângulos não oficiais da Unitree (ver fonte)
    public string fonte;
    public bool parar;          // true: trava as juntas nos alvos atuais (sem quadros)
    public Quadro[] quadros = new Quadro[0];

    public string Rotulo => aproximado ? $"{nome} (aproximado)" : nome;

    public float DuracaoTotal
    {
        get { float t = 0f; foreach (var k in quadros) t += k.duracao; return t; }
    }
}

public static class MovimentosCatalogo
{
    // A mesma pose (hip, thigh, calf) nas quatro pernas.
    public static float[] Perna(float hip, float thigh, float calf) =>
        new[] { hip, thigh, calf, hip, thigh, calf, hip, thigh, calf, hip, thigh, calf };

    // Em pé: pose nominal do trote do nosso simulador, pé sob o quadril a 0,30 m
    // (sim/simulate_python/go2_gait.py:76 body_height = 0.30 e :133 leg_ik(0.0, -body_height),
    // com as coxas/canelas de 0,213 m de :35-36). thigh = 0,7894649, calf = -1,5789297 rad.
    // Na Unity e no MuJoCo dá o corpo a 0,303 m (docs/experimentos.md:106-107, altura final).
    public static readonly float[] EmPe = Perna(0f, 0.7894649f, -1.5789297f);

    // Deitado (aproximado): parte da SIT_POSE de sim/simulate_python/go2_gait.py:47 (0, 1.36, -2.65),
    // com coxa 1,9 e joelho -2,60 rad. Motivo (medido no Go2Movimentos.TestBatch): com a SIT_POSE as
    // pernas sustentam o corpo, o kp 60 deixa o joelho ceder ~0,07 rad e ele passava do limite do URDF
    // (calf lower = -2.7227, go2_description.urdf:160). Com a coxa mais dobrada os pés ficam ~6 cm
    // para trás e mais altos, o corpo apoia no chão como o Go2 real deitado e as pernas quase não
    // fazem força: o joelho fica com >= 0,02 rad de folga e o corpo a ~0,104 m (com a SIT_POSE eram
    // 0,107 m, docs/velocidade.md:66). O comentário de go2_gait.py:46 cita o stand_go2.py da Unitree,
    // mas lá a pose deitada é outra (1.22187, -2.44375, unitree_mujoco/example/python/stand_go2.py:17-20,
    // commit 1eb6642), com o corpo bem mais alto.
    public static readonly float[] Deitado = Perna(0f, 1.9f, -2.60f);

    // Mesma duração e interpolação (smoothstep) do deitar/levantar do trote (go2_gait.py:48 e :228).
    const float Transicao = 1.5f;

    const string FonteGait = "sim/simulate_python/go2_gait.py (fork BSD-3 do unitree_mujoco, ver THIRD_PARTY_NOTICES.md)";

    public static readonly Movimento[] Todos =
    {
        new Movimento
        {
            nome = "Levantar",
            descricao = "Vai da pose atual para a pose em pé (corpo a ~0,30 m) em 1,5 s.",
            aproximado = true,
            fonte = FonteGait + ": pose nominal do trote, :76 e :133",
            quadros = new[] { new Quadro(Transicao, EmPe) },
        },
        new Movimento
        {
            nome = "Deitar",
            descricao = "Vai da pose atual para a pose deitada (corpo apoiado no chão a ~0,10 m) em 1,5 s.",
            aproximado = true,
            fonte = FonteGait + ": SIT_POSE de :47 ajustada (coxa 1,9, joelho -2,60 rad) para o corpo apoiar no chão",
            quadros = new[] { new Quadro(Transicao, Deitado) },
        },
        new Movimento
        {
            nome = "Parar",
            descricao = "Interrompe o movimento e trava as juntas nos alvos atuais.",
            aproximado = false,
            fonte = "sem ângulos: mantém os alvos atuais das juntas",
            parar = true,
        },
    };

    // Pose em que o robô começa ao apertar Play (o Go2 real liga deitado).
    public static float[] PoseInicial => Deitado;

    public static Movimento Buscar(string nome) => Array.Find(Todos, m => m.nome == nome);
}
