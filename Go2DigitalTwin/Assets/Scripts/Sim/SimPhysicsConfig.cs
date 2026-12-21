// Parâmetros físicos do modo Sim e as funções que os aplicam ao Go2 importado.
//
// Fonte única de verdade: config/go2_physics.yaml (valores do MJCF com a linha citada + seção
// unity_tuning). A Unity não lê YAML: scripts/gen_unity_physics.py gera
// Assets/StreamingAssets/go2_physics.json, lido aqui com JsonUtility. Não edite o JSON à mão.
//
// Unidades da ArticulationDrive na Unity 2022.3 (documentação oficial):
//   target    : graus para movimento angular
//               https://docs.unity3d.com/2022.3/Documentation/ScriptReference/ArticulationDrive-target.html
//   stiffness : N.m/rad
//               https://docs.unity3d.com/2022.3/Documentation/ScriptReference/ArticulationDrive-stiffness.html
//   damping   : N.m.s/rad
//               https://docs.unity3d.com/2022.3/Documentation/ScriptReference/ArticulationDrive-damping.html
//   jointPosition (ArticulationReducedSpace): rad
//               https://docs.unity3d.com/2022.3/Documentation/ScriptReference/ArticulationBody-jointPosition.html
// Por isso só o alvo é convertido de rad para grau; kp e kd do ROS (N.m/rad, N.m.s/rad) entram
// direto (stiffness_scale = 1, conferido no teste de degrau, ver config/go2_physics.yaml).

using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

[Serializable]
public class SimMaterialConfig
{
    public float static_friction;
    public float dynamic_friction;
    public float bounciness;
    public string friction_combine = "Average";

    public PhysicMaterial Create(string name)
    {
        var m = new PhysicMaterial(name);
        Apply(m);
        return m;
    }

    public void Apply(PhysicMaterial m)
    {
        m.staticFriction = static_friction;
        m.dynamicFriction = dynamic_friction;
        m.bounciness = bounciness;
        m.frictionCombine = ParseCombine(friction_combine);
        m.bounceCombine = PhysicMaterialCombine.Minimum;
    }

    public static PhysicMaterialCombine ParseCombine(string s) =>
        (PhysicMaterialCombine)Enum.Parse(typeof(PhysicMaterialCombine), s, true);
}

[Serializable]
public class SimStepTestConfig
{
    public string joint;
    public float amplitude_rad;
    public float t_step_s;
    public float duration_s;
    public float kp;
    public float kd;
    public float base_height_m;
    public string[] joint_names;
    public float[] nominal_rad;
}

[Serializable]
public class SimPhysicsConfig
{
    public const string FileName = "go2_physics.json";

    public string source;
    public string source_sha256;
    // Do MJCF (SI)
    public float torque_hip, torque_thigh, torque_calf;
    public float joint_damping, joint_armature, joint_frictionloss;
    public float kp_default, kd_default;
    // Ajuste da Unity
    public float fixed_timestep = 0.002f;
    public int solver_iterations = 6;
    public int solver_velocity_iterations = 1;
    public float stiffness_scale = 1f;
    public bool add_joint_damping_to_drive = true;
    // Fração do joints.armature somada como inércia ao link filho de cada tipo de junta.
    public float armature_scale_hip = 1f, armature_scale_thigh = 1f, armature_scale_calf = 1f;
    public float joint_friction;
    // Atrito seco da junta (frictionloss do MJCF) emulado com um par de torques por passo.
    public bool frictionloss_emulation;
    public float frictionloss_velocity_eps = 0.05f;
    public float body_linear_damping, body_angular_damping;
    public float massless_link_mass = 0.001f;
    public float massless_link_inertia = 1e-6f;
    public string[] massless_links = new string[0];
    public SimMaterialConfig foot_material, floor_material, robot_material;
    public string command_mode = "hold";
    public float min_body_height = 0.15f;
    public float max_tilt_deg = 45f;
    public SimStepTestConfig step_test;

    public static string DefaultPath => Path.Combine(Application.streamingAssetsPath, FileName);

    public static SimPhysicsConfig Load(string path = null)
    {
        path = path ?? DefaultPath;
        if (!File.Exists(path))
            throw new FileNotFoundException($"[Sim] {path} não existe: rode python3 scripts/gen_unity_physics.py", path);
        var cfg = JsonUtility.FromJson<SimPhysicsConfig>(File.ReadAllText(path));
        if (cfg.foot_material == null || cfg.floor_material == null || cfg.robot_material == null)
            throw new Exception($"[Sim] {path} sem os materiais: regenere com scripts/gen_unity_physics.py");
        return cfg;
    }

    // ---- Valores por junta ----

    public float TorqueLimit(string joint)
    {
        if (joint.EndsWith("_hip_joint")) return torque_hip;
        if (joint.EndsWith("_thigh_joint")) return torque_thigh;
        if (joint.EndsWith("_calf_joint")) return torque_calf;
        throw new ArgumentException($"junta desconhecida: {joint}");
    }

    public float ArmatureScale(string joint) =>
        joint.EndsWith("_hip_joint") ? armature_scale_hip :
        joint.EndsWith("_thigh_joint") ? armature_scale_thigh : armature_scale_calf;

    public float Stiffness(float kp) => kp * stiffness_scale;

    public float Damping(float kd) => (kd + (add_joint_damping_to_drive ? joint_damping : 0f)) * stiffness_scale;

    // ---- Aplicação ----

    public void ApplyGlobal()
    {
        Time.fixedDeltaTime = fixed_timestep;
        Physics.defaultSolverIterations = solver_iterations;
        Physics.defaultSolverVelocityIterations = solver_velocity_iterations;
    }

    // Massa dos links sem <inertial>, amortecimento de corpo, jointFriction, solver e armature
    // (como inércia extra do link filho em torno do eixo da junta). joints = 12 juntas atuadas.
    public void ApplyBodies(GameObject robotRoot, IDictionary<string, ArticulationBody> joints)
    {
        var massless = new HashSet<string>(massless_links);
        foreach (var ab in robotRoot.GetComponentsInChildren<ArticulationBody>(true))
        {
            ab.linearDamping = body_linear_damping;
            ab.angularDamping = body_angular_damping;
            ab.jointFriction = joint_friction;
            ab.solverIterations = solver_iterations;
            ab.solverVelocityIterations = solver_velocity_iterations;
            if (massless.Contains(ab.name))
            {
                ab.mass = massless_link_mass;
                ab.inertiaTensor = Vector3.one * massless_link_inertia;
                ab.inertiaTensorRotation = Quaternion.identity;
            }
        }
        foreach (var kv in joints)
        {
            float arm = joint_armature * ArmatureScale(kv.Key);
            if (arm > 0f) AddInertiaAboutJointAxis(kv.Value, arm);
        }
    }

    // Reaproveita os materiais já criados (prev*), para não criar instâncias novas a cada
    // ApplyConfig (varredura -stepVariants); só cria na primeira chamada.
    public void ApplyMaterials(GameObject robotRoot, Collider ground,
                               PhysicMaterial prevFoot, PhysicMaterial prevRobot, PhysicMaterial prevFloor,
                               out PhysicMaterial foot, out PhysicMaterial robot, out PhysicMaterial floor)
    {
        foot = Reuse(foot_material, prevFoot, "Go2Foot (go2_physics.json)");
        robot = Reuse(robot_material, prevRobot, "Go2Robot (go2_physics.json)");
        floor = Reuse(floor_material, prevFloor, "Ground (go2_physics.json)");
        foreach (var c in robotRoot.GetComponentsInChildren<Collider>(true))
            c.sharedMaterial = IsFootCollider(c) ? foot : robot;
        if (ground != null) ground.sharedMaterial = floor;
    }

    static PhysicMaterial Reuse(SimMaterialConfig c, PhysicMaterial prev, string name)
    {
        if (prev == null) return c.Create(name);
        c.Apply(prev);
        return prev;
    }

    // Colisores do pé: abaixo do link *_foot (esfera de 0,022 m do URDF).
    public static bool IsFootCollider(Collider c)
    {
        for (var t = c.transform; t != null; t = t.parent)
        {
            if (t.name.EndsWith("_foot")) return true;
            if (t.GetComponent<ArticulationBody>() != null) return false;
        }
        return false;
    }

    // frictionloss do MuJoCo (atrito seco, N.m) emulado: torque -frictionloss * sat(w/eps) em torno
    // do eixo da junta, aplicado ao link filho e o oposto ao pai (torque interno, só mexe na junta).
    // w = velocidade angular relativa filho-pai projetada no eixo, então o torque sempre dissipa,
    // sem depender da convenção de sinal do jointPosition. Vale por um passo: chame a cada passo.
    public void ApplyFrictionLoss(ArticulationBody ab, ArticulationBody parent)
    {
        if (!frictionloss_emulation || joint_frictionloss <= 0f || parent == null) return;
        Vector3 axis = ab.transform.rotation * (ab.anchorRotation * Vector3.right);
        float w = Vector3.Dot(ab.angularVelocity - parent.angularVelocity, axis);
        float tau = -joint_frictionloss * Mathf.Clamp(w / frictionloss_velocity_eps, -1f, 1f);
        ab.AddTorque(axis * tau);
        parent.AddTorque(-axis * tau);
    }

    public static ArticulationBody ParentBody(ArticulationBody ab) =>
        ab.transform.parent != null ? ab.transform.parent.GetComponentInParent<ArticulationBody>() : null;

    // Drive de posição da junta: alvo em rad (convertido para grau), ganhos do ROS.
    public void SetDrive(ArticulationBody ab, string joint, float targetRad, float kp, float kd)
    {
        var d = ab.xDrive;
        d.driveType = ArticulationDriveType.Force;
        d.target = targetRad * Mathf.Rad2Deg * MirrorController.JointSign;
        d.targetVelocity = 0f;
        d.stiffness = Stiffness(kp);
        d.damping = Damping(kd);
        d.forceLimit = TorqueLimit(joint);
        ab.xDrive = d;
    }

    // Armature do MuJoCo = inércia refletida do rotor somada à diagonal da matriz de massa da
    // própria junta. Na ArticulationBody (PhysX 4) não existe; o mais próximo é somar "arm" à
    // inércia do link filho em torno de um eixo paralelo ao da junta passando pelo centro de massa
    // (o termo diagonal da junta fica igual, mas as juntas acima na cadeia com eixo paralelo também
    // enxergam essa inércia: a do calf entra também na diagonal do thigh, por isso o YAML tem uma
    // escala por tipo de junta).
    public static void AddInertiaAboutJointAxis(ArticulationBody ab, float arm)
    {
        // Eixo da junta revoluta = eixo x do frame da âncora, no frame local do corpo filho.
        Vector3 a = (ab.anchorRotation * Vector3.right).normalized;
        Quaternion r = ab.inertiaTensorRotation;
        Vector3 d = ab.inertiaTensor;
        var I = new double[3, 3];
        var ex = new[] { r * Vector3.right, r * Vector3.up, r * Vector3.forward };
        var dv = new double[] { d.x, d.y, d.z };
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                double s = 0;
                for (int k = 0; k < 3; k++) s += ex[k][i] * dv[k] * ex[k][j];
                I[i, j] = s + arm * a[i] * a[j];
            }
        Jacobi3(I, out var eval, out var evec);
        var c1 = new Vector3((float)evec[0, 1], (float)evec[1, 1], (float)evec[2, 1]);
        var c2 = new Vector3((float)evec[0, 2], (float)evec[1, 2], (float)evec[2, 2]);
        Quaternion q = Quaternion.LookRotation(c2, c1); // colunas c0 = c1 x c2, c1, c2 (det = +1)
        Vector3 x = q * Vector3.right, y = q * Vector3.up, z = q * Vector3.forward;
        ab.inertiaTensorRotation = q;
        ab.inertiaTensor = new Vector3(Quad(I, x), Quad(I, y), Quad(I, z));
    }

    static float Quad(double[,] m, Vector3 v)
    {
        double s = 0;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) s += v[i] * m[i, j] * v[j];
        return (float)s;
    }

    // Autovalores/autovetores de matriz simétrica 3x3 (Jacobi cíclico).
    static void Jacobi3(double[,] src, out double[] eval, out double[,] v)
    {
        var a = (double[,])src.Clone();
        v = new double[3, 3] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (int sweep = 0; sweep < 50; sweep++)
        {
            double off = Math.Abs(a[0, 1]) + Math.Abs(a[0, 2]) + Math.Abs(a[1, 2]);
            if (off < 1e-15) break;
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (Math.Abs(a[p, q]) < 1e-18) continue;
                    double theta = (a[q, q] - a[p, p]) / (2 * a[p, q]);
                    double t = Math.Sign(theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    if (theta == 0) t = 1;
                    double c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        double akp = a[k, p], akq = a[k, q];
                        a[k, p] = c * akp - s * akq;
                        a[k, q] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double apk = a[p, k], aqk = a[q, k];
                        a[p, k] = c * apk - s * aqk;
                        a[q, k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[k, p], vkq = v[k, q];
                        v[k, p] = c * vkp - s * vkq;
                        v[k, q] = s * vkp + c * vkq;
                    }
                }
        }
        eval = new[] { a[0, 0], a[1, 1], a[2, 2] };
    }
}
