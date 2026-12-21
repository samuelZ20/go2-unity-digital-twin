# Agentes de IA do projeto

Este projeto usa agentes de IA em duas camadas, para praticar técnicas de engenharia de IA:

1. **Subagentes do Claude Code** (`.claude/agents/`): especialistas que o Claude Code chama
   enquanto você trabalha no terminal. Usam a sua assinatura do Claude, sem custo extra.
2. **Orquestrador com o Claude Agent SDK** (`agentes/orquestrador.py`): um programa Python que
   coordena os mesmos agentes sem você no meio. Usa uma chave de API, cobrada por uso.

Os dois leem as mesmas definições em `.claude/agents/`, então você ajusta um agente num lugar só.

## Os agentes

| Agente | Para que serve | Pode editar? |
| --- | --- | --- |
| `unity-dev` | C#, cenas, física (ArticulationBody), scripts de editor em modo batch | Sim |
| `ros2-ponte` | ROS 2 Lyrical, ROS-TCP-Connector, `/joint_states`, MuJoCo | Sim |
| `revisor` | Revisa o `git diff` e termina com `VEREDITO: APROVADO` ou `REVISAR` | Não |

Pesquisa, planejamento e o relatório da FAPEMIG ficam com os Bots do OpenBot (Gerente Go2 e
Redator FAPEMIG), que preparam os pedidos que você cola aqui.

O `CLAUDE.md` na raiz dá a todos o contexto do projeto (ambiente, comandos, regras).

---

## Parte 1: subagentes no Claude Code

Não precisa instalar nada além do Claude Code, que você já usa.

```bash
cd ~/go2-unity-digital-twin            # ajuste para onde está o seu clone
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat
claude
```

Os agentes de `.claude/agents/` aparecem sozinhos. Formas de usar:

- **Automática:** descreva a tarefa e o Claude escolhe o agente pela `description`.
  Ex.: `faça as juntas do Go2 irem para a pose deitada ao apertar Play`.
- **Pelo nome:** `use o agente revisor para revisar o que mudou`.
- **Com @:** digite `@` e escolha o agente, ou escreva `@agent-revisor revise o que mudou`.
- **Em sequência:** `use o ros2-ponte para publicar /joint_states do unitree_mujoco, depois o
  unity-dev para aplicar as juntas no Go2, e no fim o revisor`.
- **A sessão inteira como um agente:** `claude --agent unity-dev`.

Para criar ou mudar um agente, edite o `.md` em `.claude/agents/`. O Claude Code recarrega em
segundos.

Os subagentes rodam na nuvem: quase não usam a RAM do notebook. O que pesa é o que eles
executam, como a Unity em modo batch.

---

## Parte 2: orquestrador com o Claude Agent SDK

### Instalação (uma vez)

```bash
cd ~/go2-unity-digital-twin
sudo apt-get install -y python3-venv
python3 -m venv .venv
source .venv/bin/activate
pip install -r agentes/requirements.txt
```

O pacote `claude-agent-sdk` já traz o Claude Code embutido. Precisa de Python 3.10 ou mais novo.

### Chave de API

O Agent SDK **não usa a assinatura do Claude**: ele precisa de uma chave de API, cobrada por uso.

1. Crie uma conta em https://platform.claude.com, adicione créditos (US$ 5 já dão para muitos
   testes) e gere uma chave em **API Keys**.
2. No terminal onde vai rodar o orquestrador:

```bash
export ANTHROPIC_API_KEY=sk-ant-...
```

Para não digitar sempre, coloque essa linha no seu `~/.bashrc`. Nunca coloque a chave em um
arquivo do repositório.

Atenção: se o Claude Code avisar que o seu `/login` expirou, rode `/login` de novo. Com
`ANTHROPIC_API_KEY` exportada no mesmo terminal, o Claude Code pode passar a usar a chave e
cobrar da API em vez da assinatura.

### Uso

Com o `.venv` ativo, na raiz do repositório:

```bash
# Modo livre: um coordenador decide quais agentes chamar
python agentes/orquestrador.py livre "Faça o twin espelhar /joint_states do unitree_mujoco (modo Mirror)"

# Modo pipeline: unity-dev implementa, revisor revisa, até aprovar (máx. 3 rodadas)
python agentes/orquestrador.py pipeline "Crie Assets/Scripts/PoseDeitada.cs que leva as 12 juntas para a pose deitada"

# Pipeline com outro implementador, 2 rodadas e limite de US$ 1 por chamada
python agentes/orquestrador.py pipeline --implementador ros2-ponte --rodadas 2 --orcamento 1 "Crie um nó rclpy que publica /joint_states com uma marcha senoidal"
```

Opções: `--orcamento` (limite em US$ por chamada, padrão 2), `--modelo` (ex.: `sonnet`),
`--rodadas`, `--implementador`.

Por segurança, o script só libera alguns comandos de terminal (`unity run`, `git diff/status/log`,
`ls`, `colcon build`, `ros2`, `python3`). Para liberar outros, edite `BASH_PERMITIDO`.

### Logs

Cada execução grava `agentes/logs/AAAAMMDD-HHMMSS-modo.jsonl` com cada ferramenta usada, cada
subagente chamado, custo, turnos e duração. Esses logs ficam fora do git e servem para comparar
execuções e escrever a parte de metodologia.

---

## Técnicas de engenharia de IA que dá para praticar aqui

1. **Engenharia de contexto:** o `CLAUDE.md` e os prompts dos agentes. Mude um prompt, rode a
   mesma tarefa de novo e compare o resultado e o custo no log.
2. **Especialização e restrição de ferramentas:** o `revisor` só lê e não edita. Menos
   ferramentas = menos erros e menos risco.
3. **Dois padrões de orquestração:** delegação dinâmica (modo livre, o modelo decide) contra
   fluxo determinístico (modo pipeline, o código decide). Compare custo e confiabilidade.
4. **Ciclo gerador-avaliador:** o pipeline implementa, revisa e corrige até aprovar.
5. **Guardrails:** limite de gasto (`max_budget_usd`), profundidade e paralelismo de subagentes,
   e lista de comandos permitidos.
6. **Observabilidade e avaliação:** os logs JSONL. Um próximo passo é montar um conjunto fixo
   de tarefas e medir taxa de aprovação, rodadas e custo por tarefa.
7. **Roteamento de modelos:** o campo `model` de cada agente (`inherit`, `opus`, `sonnet`,
   `haiku`). Teste um modelo mais barato em agentes simples e meça se a qualidade se mantém.

## Documentação

- Subagentes do Claude Code: https://code.claude.com/docs/en/sub-agents
- Agent SDK, início rápido: https://code.claude.com/docs/en/agent-sdk/quickstart
- Subagentes no Agent SDK: https://code.claude.com/docs/en/agent-sdk/subagents
- Referência Python: https://code.claude.com/docs/en/agent-sdk/python
