// Teste de degrau de uma junta com a base fixa, igual ao --step-test do MuJoCo
// (sim/simulate_python/step_test.py):
// - base soldada ao mundo a base_height_m acima do chão, sem rotação;
// - 12 juntas começam paradas na pose nominal do trote, com o mesmo PD (kp, kd);
// - em t = t_step_s o alvo da junta escolhida passa a nominal + amplitude_rad;
// - uma linha por passo de física: t, alvo e posição ANTES do passo (como no MuJoCo), e mais uma
//   linha no fim.
// Roda em Play: troca a física para modo Script e avança com Physics.Simulate, então o resultado
// não depende da taxa de quadros. Chamado por Go2Sim.StepTestBatch (Assets/Editor/Go2Sim.cs).

using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

public static class SimStepTest
{
    public struct Sample
    {
        public double t;
        public float target, position;
    }

    public static List<Sample> Run(SimController sc, SimPhysicsConfig cfg)
    {
        var st = cfg.step_test;
        if (st == null || st.joint_names == null || st.joint_names.Length != st.nominal_rad.Length)
            throw new System.Exception("[SimStep] step_test ausente no go2_physics.json");
        sc.StopControl();
        sc.ApplyConfig(cfg);

        var root = sc.rootBody;
        float groundY = sc.ground != null ? sc.ground.bounds.max.y : 0f;
        root.immovable = true;
        var p = root.transform.position;
        root.TeleportRoot(new Vector3(p.x, groundY + st.base_height_m, p.z), Quaternion.identity);

        foreach (var ab in root.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (ab.isRoot) continue;
            if (ab.dofCount == 1) ab.jointVelocity = new ArticulationReducedSpace(0f); // só há juntas revolutas e fixas
        }
        for (int i = 0; i < st.joint_names.Length; i++)
        {
            if (!sc.TryGetJoint(st.joint_names[i], out var ab)) throw new System.Exception($"[SimStep] junta {st.joint_names[i]} não mapeada");
            ab.jointPosition = new ArticulationReducedSpace(st.nominal_rad[i] * MirrorController.JointSign);
            ab.jointVelocity = new ArticulationReducedSpace(0f);
            cfg.SetDrive(ab, st.joint_names[i], st.nominal_rad[i], st.kp, st.kd);
        }
        if (!sc.TryGetJoint(st.joint, out var jab)) throw new System.Exception($"[SimStep] junta {st.joint} não mapeada");
        float q0 = st.nominal_rad[System.Array.IndexOf(st.joint_names, st.joint)];
        float q1 = q0 + st.amplitude_rad;

        var bodies = new ArticulationBody[st.joint_names.Length];
        var parents = new ArticulationBody[bodies.Length];
        for (int j = 0; j < bodies.Length; j++)
        {
            sc.TryGetJoint(st.joint_names[j], out bodies[j]);
            parents[j] = SimPhysicsConfig.ParentBody(bodies[j]);
        }

        var prevMode = Physics.simulationMode;
        Physics.simulationMode = SimulationMode.Script;
        float dt = cfg.fixed_timestep;
        int n = Mathf.RoundToInt(st.duration_s / dt);
        var rows = new List<Sample>(n + 1);
        float target = q0;
        for (int k = 0; k < n; k++)
        {
            double t = k * (double)dt;
            target = t >= st.t_step_s - 1e-9 ? q1 : q0;
            rows.Add(new Sample { t = t, target = target, position = jab.jointPosition[0] * MirrorController.JointSign });
            cfg.SetDrive(jab, st.joint, target, st.kp, st.kd);
            for (int j = 0; j < bodies.Length; j++) cfg.ApplyFrictionLoss(bodies[j], parents[j]);
            Physics.Simulate(dt);
        }
        rows.Add(new Sample { t = n * (double)dt, target = target, position = jab.jointPosition[0] * MirrorController.JointSign });
        Physics.simulationMode = prevMode;
        return rows;
    }

    public static void WriteCsv(string path, List<Sample> rows)
    {
        var sb = new StringBuilder("t,target,position\n");
        foreach (var r in rows)
            sb.Append(r.t.ToString("F6", CultureInfo.InvariantCulture)).Append(',')
              .Append(r.target.ToString("F6", CultureInfo.InvariantCulture)).Append(',')
              .Append(r.position.ToString("F6", CultureInfo.InvariantCulture)).Append('\n');
        Directory.CreateDirectory(Path.GetDirectoryName(path));
        File.WriteAllText(path, sb.ToString());
    }
}
