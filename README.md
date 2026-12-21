# Go2 Unity Digital Twin

Gêmeo digital do quadrúpede **Unitree Go2** na Unity, parte do projeto que já
integra ROS 2 e MuJoCo.

![Go2 importado na Unity](docs/img/go2_importado.png)

## Conteúdo

- `Go2DigitalTwin/`: projeto Unity **2022.3.62f3** (Built-in Render Pipeline, Quality Low, sem sombras)
  - `Assets/URDF/go2_description/`: descrição do robô (cópia de `unitree_ros/robots/go2_description`)
  - `Assets/Editor/Go2Importer.cs`: importa o URDF (eixo Y, Mesh Decomposer Unity), deixa a base imóvel, cria o chão e salva a cena
  - `Assets/Scenes/Go2Twin.unity`: cena com o Go2
- Pacotes: URDF Importer v0.5.2 e ROS-TCP-Connector v0.7.0

## Uso pelo Unity CLI (modo batch)

```bash
# Necessário no Ubuntu 26.04: a Unity 2022.3 pede libxml2.so.2 (ver abaixo)
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat

# Reimportar o robô e regravar a cena
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.ImportBatch

# Conferir a cena (malhas, scripts, base imóvel)
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.VerifyBatch

# Capturar a câmera da cena para docs/img/go2_importado.png (usa a GPU)
unity run Go2DigitalTwin -- -executeMethod Go2Importer.CaptureBatch
```

### Compatibilidade com Ubuntu 26.04

O Ubuntu 26.04 só traz `libxml2.so.16`. A pasta `~/.local/lib/unity-compat` contém
`libxml2.so.2` (2.9.14) e `libicu*.so.74`, extraídas dos pacotes oficiais do Ubuntu 24.04
(`libxml2_2.9.14+dfsg-1.3ubuntu3.10`, `libicu74_74.2-1ubuntu3.3`). Não mexe no sistema.

## Agentes de IA

O projeto usa subagentes do Claude Code (`.claude/agents/`) e um orquestrador com o
Claude Agent SDK (`agentes/`). Veja [agentes/README.md](agentes/README.md).

## Licença

[Apache 2.0](LICENSE). A descrição do robô em `Assets/URDF/go2_description` vem do
repositório `unitree_ros` da Unitree e mantém a licença original dele (BSD, segundo o `package.xml`).
