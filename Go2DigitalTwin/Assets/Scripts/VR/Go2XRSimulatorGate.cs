// Liga o XR Device Simulator só quando não há headset: se o XR Plug-in Management iniciou um loader
// (OpenXR com runtime e óculos), o simulador fica desligado, porque ele removeria o HMD real do
// Input System e tomaria o teclado. O GameObject do simulador é salvo desligado na cena VR, para
// nenhum OnEnable dele rodar antes desta decisão (o XR inicia antes do carregamento da cena).

using UnityEngine;
using UnityEngine.XR.Management;

public class Go2XRSimulatorGate : MonoBehaviour
{
    public GameObject deviceSimulator;

    public bool SimulatorActive { get; private set; }

    void Awake()
    {
        var loader = XRGeneralSettings.Instance != null && XRGeneralSettings.Instance.Manager != null
            ? XRGeneralSettings.Instance.Manager.activeLoader : null;
        SimulatorActive = loader == null;
        if (deviceSimulator != null) deviceSimulator.SetActive(SimulatorActive);
        Debug.Log(loader == null
            ? "[Go2VR] Sem runtime XR ativo: XR Device Simulator ligado"
            : $"[Go2VR] XR ativo ({loader.name}): XR Device Simulator desligado");
    }
}
