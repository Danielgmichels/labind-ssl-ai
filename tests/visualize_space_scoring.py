import os
import sys
import argparse

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.append(PROJECT_ROOT)
PROTO_MSGS_DIR = os.path.join(PROJECT_ROOT, "proto_msg")
if PROTO_MSGS_DIR not in sys.path:
    sys.path.append(PROTO_MSGS_DIR)

# Auto-injeção do .venv local para garantir acesso a matplotlib, etc.
venv_site_packages = os.path.join(
    PROJECT_ROOT, ".venv", "lib", f"python{sys.version_info.major}.{sys.version_info.minor}", "site-packages"
)
if os.path.isdir(venv_site_packages) and venv_site_packages not in sys.path:
    sys.path.insert(0, venv_site_packages)

import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.colors import Normalize
from matplotlib.cm import ScalarMappable

from world.world_model import WorldModel
from world.Blackboard import Blackboard
from navigation.APF import ProportionalController
from communication.ActionClient import ActionClient
from strategy.space_scoring import get_best_free_space_decision
from benchmarks.visualize_path import draw_ssl_field


def render_space_grid(world, bb, robot_id=2, side_y=None):
    """
    Renderiza um mapa de calor ASCII no terminal mostrando o campo e os scores
    de cada candidato no grid para visualização imediata da tomada de decisão.
    """
    decision = get_best_free_space_decision(world, bb, robot_id, side_y=side_y)
    best_target = decision.best_target_point

    ball = world.get_ball()
    opponents = [(opp.x, opp.y) for opp in world.get_opponent_team().values() if opp.visible]
    teammates = [(m.x, m.y) for r_id, m in world.get_my_team().items() if m.visible and r_id != robot_id]

    print("\n" + "=" * 75)
    print("        MAPA DE CALOR: FREE-SPACE POSITIONING ENGINE (SSL)")
    print("=" * 75)
    print(f"Bola: ({ball.x:.2f}, {ball.y:.2f}) | Gol Inimigo x: {world.field.enemy_goal_x:.2f}")
    print(f"Oponentes ({len(opponents)}): {opponents}")
    print(f"Companheiros ({len(teammates)}): {teammates}")
    best_score = decision.best_candidate.score if decision.best_candidate else 0.0
    print(f"Alvo Escolhido: {best_target} (Score: {best_score:.2f})")
    print("-" * 75)

    scores_dict = {c.target_point: c.score for c in decision.all_candidates}
    xs = sorted(list(set(c.target_point[0] for c in decision.all_candidates)))
    ys = sorted(list(set(c.target_point[1] for c in decision.all_candidates)), reverse=True)

    print("   Y \\ X  " + "".join(f"{x:6.1f}" for x in xs))
    for y in ys:
        row_str = f"{y:6.1f} | "
        for x in xs:
            pt = (round(x, 2), round(y, 2))
            is_opp = any(abs(ox - x) < 0.25 and abs(oy - y) < 0.25 for ox, oy in opponents)
            is_ball = (abs(ball.x - x) < 0.25 and abs(ball.y - y) < 0.25)
            is_best = (best_target is not None and abs(best_target[0] - x) < 0.01 and abs(best_target[1] - y) < 0.01)

            if is_best:
                row_str += "  \033[92m★WIN\033[0m"
            elif is_ball:
                row_str += "  \033[93m●BAL\033[0m"
            elif is_opp:
                row_str += "  \033[91m▲OPP\033[0m"
            elif pt in scores_dict:
                sc = scores_dict[pt]
                if sc <= 0.0:
                    row_str += "  \033[90m .BL\033[0m"
                elif sc < 0.45:
                    row_str += f"  \033[31m{sc:4.2f}\033[0m"
                elif sc < 0.70:
                    row_str += f"  \033[33m{sc:4.2f}\033[0m"
                else:
                    row_str += f"  \033[32m{sc:4.2f}\033[0m"
            else:
                row_str += "      "
        print(row_str)

    print("=" * 75)
    print("Legenda: ★WIN = Alvo Escolhido | ▲OPP = Oponente | ●BAL = Bola | .BL = Bloqueado (Score 0)")
    print("         Verde: Score >= 0.70  | Amarelo: 0.45 <= Score < 0.70 | Vermelho: < 0.45")
    print("=" * 75 + "\n")
    return decision


def plot_space_scoring_field(world, bb, robot_id=2, side_y=None, save_path=None, show=True):
    """
    Gera visualização 2D do campo completo SSL em Matplotlib (300 DPI) com mapa de calor
    dos candidatos do Free-Space Positioning Engine, ideal para artigos científicos.
    """
    decision = get_best_free_space_decision(world, bb, robot_id, side_y=side_y)
    best_target = decision.best_target_point
    best_score = decision.best_candidate.score if decision.best_candidate else 0.0

    ball = world.get_ball()
    opponents = [(r_id, opp.x, opp.y) for r_id, opp in world.get_opponent_team().items() if opp.visible]
    teammates = [(r_id, m.x, m.y) for r_id, m in world.get_my_team().items() if m.visible]

    fig, ax = plt.subplots(figsize=(10.5, 6.5))
    draw_ssl_field(ax)
    # Enquadra apenas a metade ofensiva superior (região relevante para o ala)
    if side_y is not None and side_y > 0:
        ax.set_xlim(-1.4, 6.3)
        ax.set_ylim(-0.4, 4.7)
    elif side_y is not None and side_y < 0:
        ax.set_xlim(-1.4, 6.3)
        ax.set_ylim(-4.7, 0.4)
    else:
        ax.set_xlim(-1.4, 6.3)
        ax.set_ylim(-4.7, 4.7)

    # 1. Plota candidatos bloqueados (Score == 0) e válidos (Score > 0)
    blocked_x, blocked_y = [], []
    valid_x, valid_y, valid_scores = [], [], []

    for c in decision.all_candidates:
        cx, cy = c.target_point
        if c.score <= 0.0:
            blocked_x.append(cx)
            blocked_y.append(cy)
        else:
            valid_x.append(cx)
            valid_y.append(cy)
            valid_scores.append(c.score)

    if blocked_x:
        ax.scatter(
            blocked_x, blocked_y,
            marker="x", s=45, color="#ff5555", alpha=0.65, linewidths=1.4,
            label="Candidato bloqueado / marcado (Score = 0.00)", zorder=3
        )

    cmap = plt.get_cmap("RdYlGn")
    norm = Normalize(vmin=0.35, vmax=1.0)

    if valid_x:
        ax.scatter(
            valid_x, valid_y,
            c=valid_scores, cmap=cmap, norm=norm,
            marker="s", s=310, edgecolors="white", linewidths=0.5, alpha=0.72,
            label="Candidatos viáveis (Score > 0)", zorder=4
        )
        cbar = fig.colorbar(ScalarMappable(norm=norm, cmap=cmap), ax=ax, fraction=0.032, pad=0.02)
        cbar.set_label("Score Tático Multi-Critério", fontsize=11)

        # Anota valores numéricos centralizados em cada célula para leitura limpa no artigo
        for vx, vy, vs in zip(valid_x, valid_y, valid_scores):
            txt_color = "black" if 0.48 <= vs <= 0.82 else "white"
            ax.text(
                vx, vy, f"{vs:.2f}",
                color=txt_color, fontsize=6.0, weight="bold", ha="center", va="center", alpha=0.92, zorder=5
            )

    # 2. Desenha oponentes (obstáculos) e raio de marcação/bloqueio
    for idx, (opp_id, ox, oy) in enumerate(opponents):
        mark_halo = patches.Circle(
            (ox, oy), 0.70, edgecolor="#ff4444", facecolor="#ff4444",
            alpha=0.10, linestyle=":", linewidth=1.2, zorder=3
        )
        ax.add_patch(mark_halo)
        opp_body = patches.Circle(
            (ox, oy), 0.11, edgecolor="white", facecolor="#d62728", linewidth=1.2, zorder=6,
            label="Adversário (obstáculo)" if idx == 0 else None
        )
        ax.add_patch(opp_body)
        ax.text(ox, oy, f"A{opp_id}", color="white", fontsize=7.5, weight="bold", ha="center", va="center", zorder=7)

    # 3. Desenha companheiros (Atacante com posse e Ala avaliado)
    winger_pos = None
    for r_id, tx, ty in teammates:
        if r_id == robot_id:
            winger_pos = (tx, ty)
            halo = patches.Circle((tx, ty), 0.22, edgecolor="#00ffff", facecolor="none", linewidth=2.0, zorder=6)
            ax.add_patch(halo)
            body = patches.Circle(
                (tx, ty), 0.11, edgecolor="white", facecolor="#0088ff", linewidth=1.2, zorder=7,
                label=f"Ala avaliado (Robô #{robot_id})"
            )
            ax.add_patch(body)
            ax.text(tx, ty, str(r_id), color="white", fontsize=8, weight="bold", ha="center", va="center", zorder=8)
        else:
            body = patches.Circle(
                (tx, ty), 0.11, edgecolor="white", facecolor="#1f77b4", linewidth=1.2, zorder=7,
                label=f"Atacante com posse (Robô #{r_id})"
            )
            ax.add_patch(body)
            ax.text(tx, ty, str(r_id), color="white", fontsize=8, weight="bold", ha="center", va="center", zorder=8)

    # 4. Bola
    ball_circle = patches.Circle(
        (ball.x, ball.y), 0.06, edgecolor="black", facecolor="#ff9900", linewidth=1.0, zorder=9,
        label="Bola"
    )
    ax.add_patch(ball_circle)

    # 5. Alvo escolhido (★WIN), linha de passe livre e deslocamento do ala
    if best_target is not None:
        bx_win, by_win = best_target
        ax.scatter(
            [bx_win], [by_win],
            marker="*", s=380, color="#00ff88", edgecolors="black", linewidths=1.1,
            label=f"Melhor Posição ({bx_win:.2f}, {by_win:.2f}) | Score={best_score:.2f}", zorder=10
        )
        # Linha de passe aberta da bola até o alvo escolhido
        ax.annotate(
            "", xy=(bx_win, by_win), xytext=(ball.x, ball.y),
            arrowprops=dict(arrowstyle="->", color="#ffdd33", lw=2.2, ls="--", shrinkA=6, shrinkB=10),
            zorder=8
        )
        ax.plot([], [], color="#ffdd33", lw=2.2, ls="--", label="Linha de passe aberta")

        # Vetor de deslocamento sugerido para o ala
        if winger_pos is not None:
            ax.annotate(
                "", xy=(bx_win, by_win), xytext=winger_pos,
                arrowprops=dict(arrowstyle="->", color="#00ffff", lw=2.2, shrinkA=10, shrinkB=10),
                zorder=8
            )
            ax.plot([], [], color="#00ffff", lw=2.2, label="Deslocamento do Ala")

    ax.set_title(
        f"Free-Space Positioning Engine (SSL) — Transição Ofensiva na Ala [Robô #{robot_id}]",
        fontsize=13, weight="bold", pad=12
    )
    ax.legend(loc="lower right", fontsize=8.0, framealpha=0.94, facecolor="white")
    plt.tight_layout()

    if save_path:
        os.makedirs(os.path.dirname(save_path), exist_ok=True)
        plt.savefig(save_path, dpi=300, bbox_inches="tight")
        print(f"[visualize_space_scoring] Figura salva em: {save_path}")

    if show:
        plt.show()
    else:
        plt.close(fig)


def build_article_transition_scenario():
    """
    Constrói cenário realista de transição ofensiva na metade superior do campo (ataque para +X):
    - Atacante #1 com a bola próximo ao meio-campo;
    - Ala esquerda (#2) buscando espaço livre na sua ala (Y > 0);
    - 4 adversários posicionados na parte superior do campo obstruindo o passe e a profundidade.
    """
    controller = ProportionalController(2.0, 2.0, 2.5, 5.0)
    action = ActionClient(port=10398)
    bb = Blackboard(controller, action)
    world = WorldModel(is_yellow=False)  # Time azul atacando para a direita (+6.0)
    bb.world_model = world

    # Bola com o atacante em transição ofensiva
    world.ball.x = 1.00
    world.ball.y = 0.40
    world.ball.visible = True
    bb.ball_pos = world.ball

    # Atacante #1 conduzindo a bola
    attacker = world.get_robot(1)
    attacker.x = 0.75
    attacker.y = 0.40
    attacker.visible = True

    # Ala esquerda #2 avaliado para recebimento de passe (Y > 0)
    winger = world.get_robot(2)
    winger.x = 1.50
    winger.y = 2.50
    winger.visible = True
    bb.my_id = 2

    # 4 obstáculos (adversários) concentrados na metade superior obstruindo linhas de passe
    opponent_coords = [
        (0, 2.00, 1.30),   # Fecha a diagonal curta da ala esquerda
        (1, 2.80, 2.30),   # Marca o corredor intermediário da ala
        (2, 3.70, 1.20),   # Protege a entrada superior da grande área
        (3, 1.80, 3.10),   # Pressiona a faixa lateral alta
    ]
    for opp_id, ox, oy in opponent_coords:
        opp = world.get_robot(opp_id, is_opponent=True)
        opp.x = ox
        opp.y = oy
        opp.visible = True

    return world, bb, action


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Visualizador do Free-Space Positioning Engine (SSL)")
    parser.add_argument("--side-y", type=float, default=1.5, help="Filtra ala (>0 esq, <0 dir). Padrão: 1.5 (ala superior).")
    parser.add_argument("--save", type=str, default=None, help="Salva figura 2D em alta resolução (ex: benchmarks/results/space_scoring.png)")
    parser.add_argument("--no-show", action="store_true", help="Não exibe a janela interativa do matplotlib")
    args = parser.parse_args()

    world, bb, action = build_article_transition_scenario()

    render_space_grid(world, bb, robot_id=2, side_y=args.side_y)
    plot_space_scoring_field(
        world, bb, robot_id=2, side_y=args.side_y,
        save_path=args.save, show=not args.no_show
    )

    if hasattr(action, 'sock') and action.sock:
        action.sock.close()
