"""Orquestrador de agentes do gêmeo digital do Go2, com o Claude Agent SDK.

Dois padrões de orquestração:

  livre     Um agente coordenador recebe a tarefa e decide sozinho quais subagentes chamar
            (delegação dinâmica, feita pelo modelo).
  pipeline  O código Python controla o fluxo: um agente implementa, o revisor revisa, e o ciclo
            se repete até o revisor aprovar ou acabarem as rodadas (fluxo determinístico).

Os subagentes vêm dos mesmos arquivos de .claude/agents/ que o Claude Code usa, então existe uma
única definição de cada agente.

Uso (na raiz do repositório, com o .venv ativo e ANTHROPIC_API_KEY definida):

  python agentes/orquestrador.py livre "Pesquise como espelhar /joint_states na Unity"
  python agentes/orquestrador.py pipeline "Crie um script que move as juntas para a pose deitada"
  python agentes/orquestrador.py pipeline --implementador ros2-ponte --rodadas 2 "..."

Cada execução grava um log JSONL em agentes/logs/ com as chamadas de ferramentas, os subagentes
usados, o custo e a duração, para você comparar execuções (observabilidade).
"""

from __future__ import annotations

import argparse
import asyncio
import json
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import yaml
from claude_agent_sdk import (
    AgentDefinition,
    AssistantMessage,
    ClaudeAgentOptions,
    ResultMessage,
    TextBlock,
    ToolUseBlock,
    query,
)

RAIZ = Path(__file__).resolve().parent.parent
PASTA_AGENTES = RAIZ / ".claude" / "agents"
PASTA_LOGS = RAIZ / "agentes" / "logs"

PROMPT_COORDENADOR = """Você é o coordenador técnico do projeto do gêmeo digital do Unitree Go2.
Você recebe uma tarefa, divide em partes e delega cada parte ao subagente certo pela ferramenta
Agent. Tarefas independentes podem rodar em paralelo. Passe a cada subagente todo o contexto de
que ele precisa (caminhos de arquivos, decisões, erros), porque ele não vê esta conversa.
Depois de qualquer mudança de código, peça ao subagente revisor para revisar. Espere os
relatórios dos subagentes antes de responder.
No fim, responda em português com: o que foi feito, por qual agente, arquivos alterados e o que
ainda falta."""


# --------------------------------------------------------------------------- agentes


@dataclass
class Agente:
    nome: str
    descricao: str
    prompt: str
    ferramentas: list[str] | None
    modelo: str | None


def carregar_agentes(pasta: Path = PASTA_AGENTES) -> dict[str, Agente]:
    """Lê os arquivos .md de .claude/agents/ (frontmatter YAML + corpo = prompt)."""
    agentes: dict[str, Agente] = {}
    for arquivo in sorted(pasta.glob("*.md")):
        texto = arquivo.read_text(encoding="utf-8")
        _, frontmatter, corpo = texto.split("---", 2)
        meta = yaml.safe_load(frontmatter)
        ferramentas = meta.get("tools")
        if isinstance(ferramentas, str):
            ferramentas = [f.strip() for f in ferramentas.split(",") if f.strip()]
        agentes[meta["name"]] = Agente(
            nome=meta["name"],
            descricao=meta["description"],
            prompt=corpo.strip(),
            ferramentas=ferramentas,
            modelo=meta.get("model"),
        )
    return agentes


def para_sdk(agentes: dict[str, Agente]) -> dict[str, AgentDefinition]:
    return {
        a.nome: AgentDefinition(
            description=a.descricao, prompt=a.prompt, tools=a.ferramentas, model=a.modelo
        )
        for a in agentes.values()
    }


# --------------------------------------------------------------------------- execução + log


@dataclass
class Execucao:
    """Resultado de uma chamada a query(), com o que interessa para análise."""

    texto_final: str = ""
    custo_usd: float = 0.0
    duracao_s: float = 0.0
    turnos: int = 0
    status: str = ""
    subagentes: list[str] = field(default_factory=list)


class Log:
    def __init__(self, modo: str):
        PASTA_LOGS.mkdir(parents=True, exist_ok=True)
        carimbo = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.caminho = PASTA_LOGS / f"{carimbo}-{modo}.jsonl"

    def registrar(self, evento: str, **dados) -> None:
        linha = {"t": datetime.now().isoformat(timespec="seconds"), "evento": evento, **dados}
        with self.caminho.open("a", encoding="utf-8") as f:
            f.write(json.dumps(linha, ensure_ascii=False) + "\n")


async def executar(
    prompt: str, opcoes: ClaudeAgentOptions, log: Log, etapa: str
) -> Execucao:
    """Roda um agente, mostra o progresso no terminal e registra tudo no log."""
    resultado = Execucao()
    inicio = time.monotonic()
    log.registrar("inicio", etapa=etapa, prompt=prompt)
    try:
        async for msg in query(prompt=prompt, options=opcoes):
            dentro_de_subagente = bool(getattr(msg, "parent_tool_use_id", None))
            if isinstance(msg, AssistantMessage):
                for bloco in msg.content:
                    if isinstance(bloco, ToolUseBlock):
                        if bloco.name in ("Agent", "Task"):
                            tipo = bloco.input.get("subagent_type", "general-purpose")
                            resultado.subagentes.append(tipo)
                            print(f"  -> delegando para o subagente: {tipo}")
                            log.registrar("subagente", etapa=etapa, tipo=tipo)
                        else:
                            prefixo = "     [sub]" if dentro_de_subagente else "  [ferramenta]"
                            print(f"{prefixo} {bloco.name}")
                            log.registrar(
                                "ferramenta",
                                etapa=etapa,
                                nome=bloco.name,
                                subagente=dentro_de_subagente,
                            )
                    elif isinstance(bloco, TextBlock) and not dentro_de_subagente:
                        print(bloco.text)
            elif isinstance(msg, ResultMessage):
                resultado.texto_final = msg.result or ""
                resultado.custo_usd = msg.total_cost_usd or 0.0
                resultado.turnos = msg.num_turns
                resultado.status = msg.subtype
    except Exception as erro:  # query() levanta depois de entregar um resultado de erro
        resultado.status = resultado.status or "erro"
        print(f"  !! a execução terminou com erro: {erro}")
        log.registrar("erro", etapa=etapa, erro=str(erro))
    resultado.duracao_s = round(time.monotonic() - inicio, 1)
    log.registrar(
        "fim",
        etapa=etapa,
        status=resultado.status,
        custo_usd=resultado.custo_usd,
        duracao_s=resultado.duracao_s,
        turnos=resultado.turnos,
        subagentes=resultado.subagentes,
    )
    return resultado


# Comandos de terminal liberados sem perguntar. O resto do Bash é negado, porque um script não
# tem como pedir aprovação a você no meio da execução.
BASH_PERMITIDO = [
    "Bash(unity run *)",
    "Bash(git diff*)",
    "Bash(git status*)",
    "Bash(git log*)",
    "Bash(ls *)",
    "Bash(colcon build*)",
    "Bash(ros2 *)",
    "Bash(python3 *)",
]


def permitidas(agente: Agente) -> list[str]:
    ferramentas = agente.ferramentas or []
    sem_bash = [f for f in ferramentas if f != "Bash"]
    return sem_bash + (BASH_PERMITIDO if "Bash" in ferramentas else [])


def opcoes_base(args: argparse.Namespace) -> dict:
    return dict(
        cwd=str(RAIZ),
        setting_sources=["project"],  # carrega o CLAUDE.md do projeto
        model=args.modelo,
        max_budget_usd=args.orcamento,
        env={
            # Limites para a árvore de agentes não crescer sem controle.
            "CLAUDE_CODE_MAX_SUBAGENT_SPAWN_DEPTH": "1",
            "CLAUDE_CODE_MAX_CONCURRENT_SUBAGENTS": "3",
            # Bibliotecas que a Unity 2022.3 precisa no Ubuntu 26.04 (ver docs/tecnico.md).
            "LD_LIBRARY_PATH": str(Path.home() / ".local" / "lib" / "unity-compat"),
        },
    )


# --------------------------------------------------------------------------- modos


async def modo_livre(tarefa: str, args: argparse.Namespace) -> None:
    log = Log("livre")
    agentes = carregar_agentes()
    print(f"Subagentes disponíveis: {', '.join(agentes)}\n")
    opcoes = ClaudeAgentOptions(
        **opcoes_base(args),
        system_prompt=PROMPT_COORDENADOR,
        agents=para_sdk(agentes),
        # Vale também para os subagentes: edições são aceitas pelo acceptEdits, e só os comandos
        # de BASH_PERMITIDO rodam no terminal.
        allowed_tools=["Read", "Glob", "Grep", "Agent", "WebSearch", "WebFetch", *BASH_PERMITIDO],
        permission_mode="acceptEdits",
    )
    r = await executar(tarefa, opcoes, log, etapa="coordenador")
    resumo(r.custo_usd, r.duracao_s, log)


async def modo_pipeline(tarefa: str, args: argparse.Namespace) -> None:
    log = Log("pipeline")
    agentes = carregar_agentes()
    impl, rev = agentes[args.implementador], agentes["revisor"]
    custo_total, tempo_total = 0.0, 0.0
    pedido = tarefa

    for rodada in range(1, args.rodadas + 1):
        print(f"\n=== Rodada {rodada}: {impl.nome} implementa ===")
        r_impl = await executar(
            pedido,
            ClaudeAgentOptions(
                **opcoes_base(args),
                system_prompt=impl.prompt,
                tools=impl.ferramentas,
                allowed_tools=permitidas(impl),
                permission_mode="acceptEdits",
            ),
            log,
            etapa=f"implementar-{rodada}",
        )
        custo_total += r_impl.custo_usd
        tempo_total += r_impl.duracao_s

        print(f"\n=== Rodada {rodada}: revisor revisa ===")
        r_rev = await executar(
            f"Tarefa original: {tarefa}\n\nRelatório do implementador:\n{r_impl.texto_final}\n\n"
            "Revise as mudanças no repositório (git diff).",
            ClaudeAgentOptions(
                **opcoes_base(args),
                system_prompt=rev.prompt,
                tools=rev.ferramentas,
                allowed_tools=["Read", "Glob", "Grep", "Bash(git diff*)", "Bash(git status*)",
                               "Bash(git log*)"],
                permission_mode="default",
            ),
            log,
            etapa=f"revisar-{rodada}",
        )
        custo_total += r_rev.custo_usd
        tempo_total += r_rev.duracao_s

        if "VEREDITO: APROVADO" in r_rev.texto_final:
            print(f"\nAprovado na rodada {rodada}.")
            log.registrar("aprovado", rodada=rodada)
            break
        pedido = (
            f"Tarefa original: {tarefa}\n\nO revisor pediu correções:\n{r_rev.texto_final}\n\n"
            "Corrija os problemas apontados."
        )
    else:
        print(f"\nO revisor não aprovou em {args.rodadas} rodada(s). Veja o log e decida.")
        log.registrar("nao_aprovado", rodadas=args.rodadas)

    resumo(custo_total, tempo_total, log)


def resumo(custo: float, tempo: float, log: Log) -> None:
    print(f"\nCusto estimado: US$ {custo:.4f} | duração: {tempo:.0f}s | log: {log.caminho}")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("modo", choices=["livre", "pipeline"])
    p.add_argument("tarefa")
    p.add_argument("--implementador", default="unity-dev", help="agente que implementa no pipeline")
    p.add_argument("--rodadas", type=int, default=3, help="máximo de rodadas no pipeline")
    p.add_argument("--orcamento", type=float, default=2.0, help="limite de gasto por chamada, em US$")
    p.add_argument("--modelo", default=None, help="ex.: opus, sonnet ou um ID completo")
    args = p.parse_args()

    if args.modo == "livre":
        asyncio.run(modo_livre(args.tarefa, args))
    else:
        asyncio.run(modo_pipeline(args.tarefa, args))


if __name__ == "__main__":
    main()
