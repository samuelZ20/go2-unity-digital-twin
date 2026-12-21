# Go2 Unity Digital Twin

Gêmeo digital do quadrúpede Unitree Go2 na Unity, para a Iniciação Científica PIBIC/FAPEMIG
(UFLA, edital PRPI nº 05/2025, vigência até 28/02/2027). Escreva em português do Brasil.

## Ambiente

- Notebook Ubuntu 26.04, Ryzen 7, ~5 GB de RAM livres. Evite abrir mais de um processo pesado
  (Unity, MuJoCo, Gazebo) ao mesmo tempo.
- Unity 2022.3.62f3, Built-in Render Pipeline, Quality Low, sem sombras.
- Pacotes Unity: URDF Importer v0.5.2 e ROS-TCP-Connector v0.7.0.
- ROS 2 Lyrical e MuJoCo no mesmo computador.
- Sem acesso ao robô real nem a óculos VR por enquanto: valide em simulação.

## Estrutura

- `Go2DigitalTwin/`: projeto Unity.
  - `Assets/Editor/Go2Importer.cs`: importa o URDF e monta a cena (modo batch).
  - `Assets/URDF/go2_description/`: descrição do robô (cópia de `unitree_ros`). Não edite.
  - `Assets/Scenes/Go2Twin.unity`: cena principal.
- `docs/`: documentação e imagens.
- `agentes/`: orquestrador com o Claude Agent SDK.
- `.claude/agents/`: subagentes do Claude Code.

## Comandos

```bash
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat   # libxml2.so.2 para a Unity no Ubuntu 26.04
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.ImportBatch
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.VerifyBatch
unity run Go2DigitalTwin -- -executeMethod Go2Importer.CaptureBatch    # usa a GPU
```

Depois de mudar código C# ou a cena, rode o `VerifyBatch` e confira a saída antes de dizer que terminou.

## Regras

- Scripts de editor ficam em `Assets/Editor/`; scripts de runtime em `Assets/Scripts/`.
- Mantenha os arquivos `.meta` junto com os assets e nunca apague um `.meta` sozinho.
- Não faça commit de `Library/`, `Temp/`, `Logs/`, `.venv/` nem de chaves de API.
