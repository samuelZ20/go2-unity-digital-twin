#!/usr/bin/env bash
# Testa o dist/Go2DigitalTwin.unitypackage num projeto Unity 2022.3 vazio, em modo batch:
#   1. cria o projeto vazio;
#   2. faz os passos de instalação do README: os 4 pacotes no Packages/manifest.json, o símbolo ROS2
#      e o Active Input Handling "Both" nas Player Settings;
#   3. importa o .unitypackage e confere que compila sem erro (nenhum "error CS" no log);
#   4. roda Go2Importer.VerifyBatch (cena Go2Twin) e Go2Package.VerifyBatch (dependências, scripts e malhas das quatro cenas) no projeto novo.
#
#   scripts/test_unitypackage.sh [PACOTE] [PASTA_DO_PROJETO_DE_TESTE]
#
# Só apaga o projeto de teste se ele estiver em /tmp/go2_*; em outro lugar, a pasta não pode existir.
# Gere o pacote antes com Go2Package.ExportBatch (ver README.md). Uma Unity por vez (~2 GB de RAM).
# Logs em /tmp/go2_pkgtest_*.log. Sai com 0 só se todas as etapas passarem.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PKG="$(realpath "${1:-$ROOT/dist/Go2DigitalTwin.unitypackage}")"
PROJ="$(realpath -m "${2:-/tmp/go2_pkgtest}")"
UNITY="${UNITY_EDITOR:-$HOME/Unity/Hub/Editor/2022.3.62f3/Editor/Unity}"
export LD_LIBRARY_PATH="$HOME/.local/lib/unity-compat${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

[ -f "$PKG" ] || { echo "pacote não encontrado: $PKG" >&2; exit 1; }
if pgrep -f "$UNITY" >/dev/null; then echo "já há uma Unity rodando; feche antes" >&2; exit 1; fi
case "$PROJ" in /tmp/go2_?*) rm -rf "$PROJ" ;; *) [ ! -e "$PROJ" ] || { echo "$PROJ já existe" >&2; exit 1; } ;; esac

unity_batch() {  # unity_batch <nome do log> <args...>
  local log="/tmp/go2_pkgtest_$1.log"; shift
  echo "== Unity $*"
  if ! timeout 900 "$UNITY" -batchmode -nographics -logFile "$log" "$@"; then
    echo "FALHOU (log: $log)"; grep -E "error CS|\[Go2|Exception" "$log" | head -20; exit 1
  fi
  if grep -q "error CS" "$log"; then
    echo "ERRO DE COMPILAÇÃO (log: $log)"; grep "error CS" "$log" | sort -u | head -20; exit 1
  fi
}

echo "== 1. Projeto vazio em $PROJ"
unity_batch create -createProject "$PROJ" -quit

echo "== 2. Pacotes, símbolo ROS2 e Input Both"
python3 - "$ROOT/Go2DigitalTwin/Packages/manifest.json" "$PROJ" <<'EOF'
import json, re, sys
src, proj = sys.argv[1], sys.argv[2]
need = ["com.unity.robotics.ros-tcp-connector", "com.unity.robotics.urdf-importer",
        "com.unity.xr.interaction.toolkit", "com.unity.xr.openxr"]
deps = json.load(open(src))["dependencies"]
path = f"{proj}/Packages/manifest.json"
m = json.load(open(path))
for k in need:
    m["dependencies"][k] = deps[k]
    print(f"   {k}: {deps[k]}")
json.dump(m, open(path, "w"), indent=2)
ps = f"{proj}/ProjectSettings/ProjectSettings.asset"
s = open(ps).read()
s, n1 = re.subn(r"scriptingDefineSymbols: \{\}", "scriptingDefineSymbols:\n    Standalone: ROS2", s)
s, n2 = re.subn(r"activeInputHandler: \d", "activeInputHandler: 2", s)
if n1 != 1 or n2 != 1:
    sys.exit(f"ProjectSettings.asset inesperado (define={n1}, input={n2})")
open(ps, "w").write(s)
EOF

echo "== 3. Importa $(basename "$PKG") ($(du -h "$PKG" | cut -f1))"
unity_batch import -projectPath "$PROJ" -importPackage "$PKG" -quit
echo "   compilou sem erro: $(grep -c "error CS" /tmp/go2_pkgtest_import.log || true) linhas com 'error CS'"

echo "== 4. Verificações no projeto novo"
unity_batch verify_importer -projectPath "$PROJ" -executeMethod Go2Importer.VerifyBatch
grep "\[Go2Import\] Verificação" /tmp/go2_pkgtest_verify_importer.log
unity_batch verify_package -projectPath "$PROJ" -executeMethod Go2Package.VerifyBatch
grep "\[Go2Package\]" /tmp/go2_pkgtest_verify_package.log

echo "OK: o pacote importa, compila e passa nas verificações num projeto 2022.3 vazio"
