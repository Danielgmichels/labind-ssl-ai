import sys
import time
import math
import signal
import socket
import zmq
import os
import struct
import argparse

from navigation.manager import NavigationManager

# 1. Descobre onde o main.py está e aponta para a pasta proto_msg interna
CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROTO_MSGS_DIR = os.path.join(CURRENT_DIR, "proto_msg")

sys.path.append(CURRENT_DIR)
sys.path.append(PROTO_MSGS_DIR) 

# 2. Imports dos módulos e protobufs
from behavior_tree.core import export_tree_to_xml
from behavior_tree.trees.master import build_master_tree
from communication.VisionClient import VisionClient
from communication.RefereeClient import RefereeClient 
from communication.ActionClient import ActionClient
from navigation.APF import ProportionalController
from strategy.Maestro import maestro_distribui_papeis
from strategy.pass_scoring import get_best_pass_decision
from strategy.shot_scoring import get_best_shot_decision
from experiments.match_logger import MatchTelemetryLogger, TacticalEventTracker

# Novos imports da arquitetura
from world.Blackboard import Blackboard
from world.world_model import WorldModel

try:
    import State_pb2
    import ssl_simulation_robot_control_pb2 
    from state import ssl_gc_referee_message_pb2
    import grSim_Packet_pb2
except ImportError as e:
    print(f"Erro crítico na importação dos Protobufs: {e}")
    sys.exit(1)


def teleporta_bola_simulador(x, y, ip="127.0.0.1", port=20011):
    """Função global para teleportar a bola rapidamente no grSim."""
    packet = grSim_Packet_pb2.grSim_Packet()
    packet.replacement.ball.x = x
    packet.replacement.ball.y = y
    packet.replacement.ball.vx = 0.0
    packet.replacement.ball.vy = 0.0
    
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.sendto(packet.SerializeToString(), (ip, port))


# Pequeno mock para garantir retrocompatibilidade com a BT
class PosMock:
    def __init__(self, x, y, yaw=0.0):
        self.x = x
        self.y = y
        self.orientation = yaw
        self.theta = yaw


ABLATION_PRESETS = {
    "V1": {"enable_utility": False, "enable_shielding": False, "planner": "LEGACY_APF"},
    "V2": {"enable_utility": True, "enable_shielding": False, "planner": "LEGACY_APF"},
    "V2B": {"enable_utility": True, "enable_shielding": True, "planner": "LEGACY_APF"},
    "V3": {"enable_utility": True, "enable_shielding": True, "planner": "C_VG"},
}


def build_arg_parser():
    parser = argparse.ArgumentParser()
    parser.add_argument("--team", default="yellow", choices=["yellow", "blue"])
    parser.add_argument(
        "--ablation",
        default="V3",
        choices=["V1", "V2", "V2B", "V3"],
        help="Ablation configuration preset."
    )
    parser.add_argument(
        "--planner",
        default=None,
        choices=["C_VG", "LEGACY_APF"],
        help="Optional planner override; defaults to ablation preset."
    )
    parser.add_argument("--no-hysteresis", action="store_true", help="Disable Maestro role hysteresis.")
    parser.add_argument("--no-pass-transfer", action="store_true", help="Disable early pass role transfer.")
    parser.add_argument("--no-free-space", action="store_true", help="Replace Free-Space positioning with fixed anchors.")
    parser.add_argument("--log-dir", default=None, help="Directory to write telemetry CSV/JSON files.")
    parser.add_argument("--run-id", default="run_001", help="Unique identifier for telemetry files.")
    parser.add_argument("--duration-s", type=float, default=0.0, help="Stop cleanly after N seconds (0 = infinite).")
    parser.add_argument("--max-cycles", type=int, default=0, help="Stop cleanly after N ticks (0 = infinite).")
    parser.add_argument("--quiet", action="store_true", help="Suppress periodic stdout prints to avoid I/O jitter.")
    return parser


def resolve_ablation_config(args):
    preset = ABLATION_PRESETS[args.ablation]
    return {
        "ablation": args.ablation,
        "planner": args.planner if args.planner is not None else preset["planner"],
        "enable_utility": preset["enable_utility"],
        "enable_shielding": preset["enable_shielding"],
        "enable_hysteresis": not args.no_hysteresis,
        "enable_pass_transfer": not args.no_pass_transfer,
        "enable_free_space": not args.no_free_space,
    }


def extract_max_pass_score(pass_dec) -> float:
    """Extract the highest pass utility score from a PassDecision."""
    if pass_dec is None:
        return 0.0
    best = getattr(pass_dec, "best_candidate", None)
    if best is not None and getattr(best, "score", None) is not None:
        return float(best.score)
    candidates = getattr(pass_dec, "all_candidates", None) or []
    return max((float(c.score) for c in candidates if getattr(c, "score", None) is not None), default=0.0)


def extract_max_shot_score(shot_dec) -> float:
    """Extract the highest shot utility score from a ShotDecision."""
    if shot_dec is None:
        return 0.0
    best = getattr(shot_dec, "best_candidate", None)
    if best is not None and getattr(best, "score", None) is not None:
        return float(best.score)
    candidates = getattr(shot_dec, "all_candidates", None) or []
    return max((float(c.score) for c in candidates if getattr(c, "score", None) is not None), default=0.0)


class _TimedNavigationProxy:
    """Wraps NavigationManager to measure per-cycle and max-robot navigation time."""

    def __init__(self, inner):
        self._inner = inner
        self.cycle_ns = 0
        self.max_robot_ns = 0

    def reset_cycle(self):
        self.cycle_ns = 0
        self.max_robot_ns = 0

    def calculate_velocity(self, *args, **kwargs):
        t0 = time.perf_counter_ns()
        res = self._inner.calculate_velocity(*args, **kwargs)
        dt = time.perf_counter_ns() - t0
        self.cycle_ns += dt
        if dt > self.max_robot_ns:
            self.max_robot_ns = dt
        return res

    def __getattr__(self, name):
        return getattr(self._inner, name)


class _TimedActionProxy:
    """Wraps ActionClient to measure comm latency and detect kicks for telemetry."""

    def __init__(self, inner):
        self._inner = inner
        self.cycle_ns = 0
        self.last_kick_robot_id = -1
        self.last_kick_speed = 0.0

    def reset_cycle(self):
        self.cycle_ns = 0
        self.last_kick_robot_id = -1
        self.last_kick_speed = 0.0

    def send_command(self, robot_id, v_forward, v_left, vw, kick_speed=0.0, kick_angle=0.0, dribbler_speed=0.0):
        t0 = time.perf_counter_ns()
        res = self._inner.send_command(
            robot_id, v_forward, v_left, vw,
            kick_speed=kick_speed, kick_angle=kick_angle, dribbler_speed=dribbler_speed,
        )
        self.cycle_ns += time.perf_counter_ns() - t0
        if kick_speed and kick_speed > 0.0:
            self.last_kick_robot_id = int(robot_id)
            self.last_kick_speed = float(kick_speed)
        return res

    def __getattr__(self, name):
        return getattr(self._inner, name)


# ==========================================
# LOOP PRINCIPAL (Integração)
# ==========================================

def main():
    parser = build_arg_parser()
    args = parser.parse_args()
    cfg = resolve_ablation_config(args)

    if not args.quiet:
        print(
            f"Iniciando Motor Tático da Behavior Tree "
            f"[team={args.team}, ablation={cfg['ablation']}, planner={cfg['planner']}]..."
        )
    
    is_yellow = (args.team == 'yellow')
    
    # A porta padrão do grSim: 10302 para Amarelo, 10301 para Azul
    porta_comando = 10302 if is_yellow else 10301
    
    # 2. Inicializa os módulos de infraestrutura
    vision = VisionClient(port=5558) 
    referee = RefereeClient(ip="224.5.23.1", port=10003)
    raw_controller = NavigationManager(planner_type=cfg["planner"], max_vel=2.0, max_acc=3.0)
    raw_action = ActionClient(port=porta_comando)

    telemetry = None
    tracker = None
    if args.log_dir:
        telemetry = MatchTelemetryLogger(
            log_dir=args.log_dir,
            run_id=args.run_id,
            metadata={
                "team": args.team,
                **cfg,
            },
        )
        tracker = TacticalEventTracker(telemetry, is_yellow=is_yellow)
        controller = _TimedNavigationProxy(raw_controller)
        action = _TimedActionProxy(raw_action)
    else:
        controller = raw_controller
        action = raw_action
    
    # 3. Inicializa o WorldModel e o Blackboard
    world = WorldModel(is_yellow=is_yellow)
    bb = Blackboard(controller, action)
    
    cycle_time = 1.0 / 60 # Define o tempo de ciclo para 60Hz
    last_debug_time = time.perf_counter()

    # Gera os diagramas visuais
    arvore_mestra = build_master_tree(
        enable_utility=cfg["enable_utility"],
        enable_shielding=cfg["enable_shielding"],
        enable_free_space=cfg["enable_free_space"],
    )
    export_tree_to_xml(arvore_mestra, "diagramas/arvore_mestra.xml")

    stop_requested = False

    def _handle_signal(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    run_start_time = time.perf_counter()
    cycle_idx = 0

    try:
        while not stop_requested:
            if args.max_cycles > 0 and cycle_idx >= args.max_cycles:
                break
            if args.duration_s > 0.0 and (time.perf_counter() - run_start_time) >= args.duration_s:
                break

            start_time = time.perf_counter()
            cycle_idx += 1
            if telemetry is not None:
                controller.reset_cycle()
                action.reset_cycle()
            
            # ==========================================
            # FASE 1: PERCEPÇÃO (Atualizar o WorldModel)
            # ==========================================
            t_perc_0 = time.perf_counter_ns()
            ref_state = referee.get_latest_state()
            if ref_state is not None:
                cmd = ref_state["command"]
                stage = ref_state["stage"]
                desig = ref_state["designated_pos"]
                desig_x, desig_y = desig if desig is not None else (None, None)
            else:
                cmd, stage, desig_x, desig_y = None, None, None, None
            
            if cmd is not None:
                # Lógica do árbitro mantida fora do WorldModel por gerar efeitos colaterais visuais/simulador
                if world.referee.command != cmd: 
                    if not args.quiet:
                        print(f"JUIZ APITOU: {cmd} (Fase: {stage})")
                    
                    bb.bola_em_jogo_forcada = False
                    if world.ball.visible:
                        bb.posicao_bola_no_apito = (world.ball.x, world.ball.y)
                    else:
                        bb.posicao_bola_no_apito = None
                        
                if desig_x is not None and desig_y is not None:
                    nova_posicao = (desig_x, desig_y)
                    if getattr(world.referee, 'designated_position', None) != nova_posicao:
                        if not args.quiet:
                            print(f"⚽ Sumatra/AutoRef: Reposicionando a bola para X:{desig_x:.2f}, Y:{desig_y:.2f}")
                        teleporta_bola_simulador(desig_x, desig_y)
                
                # Atualiza efetivamente a camada de percepção
                designated_tuple = (desig_x, desig_y) if desig_x is not None else None
                world.update_referee(cmd, stage, designated_tuple)
                
            state = vision.get_latest_state()
            if state is not None:
                world.update_vision(state.last_seen_world) 

            # ==========================================
            # FASE 1.5: CAMADA DE COMPATIBILIDADE
            # ==========================================
            # Alimentamos o Blackboard para não quebrar a Behavior Tree e Actions atuais
            
            bb.world_model = world
            bb.is_yellow = world.is_yellow
            bb.our_goal_x = world.field.our_goal_x
            bb.enemy_goal_x = world.field.enemy_goal_x
            bb.referee_command = world.referee.command
            bb.referee_stage = world.referee.stage
            
            if world.ball.visible:
                # Duck typing 
                # para imitar o Protobuf
                world.ball.pos = PosMock(world.ball.x, world.ball.y)
                bb.ball_pos = world.ball
                bb.ball_vel_x = world.ball.vx
                bb.ball_vel_y = world.ball.vy
                
                # DETECTOR DE BOLA EM JOGO (O Hack do Juiz)
                is_free_kick = bb.referee_command in [
                    "DIRECT_FREE_YELLOW", "INDIRECT_FREE_YELLOW", 
                    "DIRECT_FREE_BLUE", "INDIRECT_FREE_BLUE"
                ]
                
                if is_free_kick and not getattr(bb, 'bola_em_jogo_forcada', False):
                    speed = math.hypot(bb.ball_vel_x, bb.ball_vel_y)
                    dist_movida = 0.0
                    if getattr(bb, 'posicao_bola_no_apito', None) is not None:
                        dist_movida = math.hypot(bb.ball_pos.x - bb.posicao_bola_no_apito[0], 
                                                 bb.ball_pos.y - bb.posicao_bola_no_apito[1])
                    
                    if speed > 1.0 or dist_movida > 1.5:
                        bb.bola_em_jogo_forcada = True
                        if not args.quiet:
                            print("⚡ I.A.: A bola andou! Forçando o NORMAL_START e desfazendo a formação!")

            # Filtra os robôs e injeta a propriedade 'pos' falsa para manter compatibilidade
            team_robots = []
            for r in world.get_my_team().values():
                if r.visible:
                    r.pos = PosMock(r.x, r.y, r.yaw)
                    r.orientation = r.yaw
                    r.theta = r.yaw
                    team_robots.append(r)
                    
            enemies_list = []
            for r in world.get_opponent_team().values():
                if r.visible:
                    r.pos = PosMock(r.x, r.y, r.yaw)
                    r.orientation = r.yaw
                    r.theta = r.yaw
                    enemies_list.append(r)
                    
            bb.enemies = enemies_list
            t_perc_ns = time.perf_counter_ns() - t_perc_0

            # ==========================================
            # FASE 2: O MAESTRO (Distribuição Tática)
            # ==========================================
            t_maestro_0 = time.perf_counter_ns()
            papeis_anteriores = getattr(bb, 'papeis', {})
            
            # Maestro agora recebe listas limpas e informações de passe em trânsito
            papeis_do_time = maestro_distribui_papeis(
                team_robots,
                getattr(bb, 'ball_pos', None),
                bb.enemy_goal_x,
                papeis_anteriores,
                id_goleiro=0,
                last_pass_time=getattr(bb, 'last_pass_time', 0.0),
                pass_target_robot=getattr(bb, 'pass_in_progress_target', getattr(bb, 'pass_target_robot', None)),
                last_passer_id=getattr(bb, 'last_passer_id', None),
                enable_hysteresis=cfg["enable_hysteresis"],
                enable_pass_transfer=cfg["enable_pass_transfer"],
            )
            
            bb.papeis = papeis_do_time
            bb.team = team_robots
            t_maestro_ns = time.perf_counter_ns() - t_maestro_0

            # ==========================================
            # FASE 3: COMPORTAMENTO E AÇÃO (Multi-Agente)
            # ==========================================
            t_bt_0 = time.perf_counter_ns()
            for robo in team_robots:
                robo_id = robo.id
                
                # Verifica se o Maestro deu um papel para este robô
                if robo_id in papeis_do_time:
                    # 1. Troca a "lente" do Blackboard para a perspectiva deste robô
                    bb.my_id = robo_id
                    bb.my_pos = robo
                    bb.my_role = papeis_do_time[robo_id]
                    bb.free_space_target = None
                    
                    # 2. CONSTRÓI OS OBSTÁCULOS PARA ESTE ROBÔ
                    bb.obstacles = []
                    # Adiciona companheiros (exceto ele mesmo)
                    for r in team_robots:
                        if r.id != bb.my_id:
                            bb.obstacles.append(r)
                    # Adiciona os inimigos
                    for r in enemies_list:
                        bb.obstacles.append(r)
                    
                    # Paredes de defesa (se configurado em bb)
                    if bb.my_role != "GOLEIRO" and hasattr(bb, 'defense_walls'):
                        bb.obstacles.extend(bb.defense_walls)
                    
                    # 3. Aciona o Cérebro
                    arvore_mestra.tick(bb)
            t_bt_total_ns = time.perf_counter_ns() - t_bt_0

            # ==========================================
            # TELEMETRIA (60 Hz)
            # ==========================================
            if telemetry is not None:
                ts_rel = start_time - run_start_time
                perception_ms = t_perc_ns / 1e6
                maestro_ms = t_maestro_ns / 1e6
                nav_ms = controller.cycle_ns / 1e6
                nav_max_ms = controller.max_robot_ns / 1e6
                comm_ms = action.cycle_ns / 1e6
                bt_util_ms = max(0.0, (t_bt_total_ns - controller.cycle_ns - action.cycle_ns) / 1e6)
                total_cycle_ms = perception_ms + maestro_ms + bt_util_ms + nav_ms + comm_ms

                carrier_id, carrier_team = tracker.detect_carrier(
                    getattr(bb, 'ball_pos', None), team_robots, enemies_list
                )
                role_switches = tracker.compute_role_switches(papeis_do_time)
                min_support_opp_dist = tracker.compute_min_support_opp_dist(
                    papeis_do_time, team_robots, enemies_list
                )
                min_inter_dist = tracker.compute_min_inter_robot_dist(team_robots, enemies_list)
                area_inv = tracker.compute_area_invasion(papeis_do_time, team_robots)

                # Avaliação passiva de passe (mesmo critério geométrico em todas variantes)
                max_pass_score = 0.0
                attacker_id = next((rid for rid, rname in papeis_do_time.items() if rname == "ATACANTE"), None)
                if attacker_id is not None and world.ball.visible:
                    try:
                        pass_dec = get_best_pass_decision(world, bb, attacker_id, only_forward=False)
                        max_pass_score = extract_max_pass_score(pass_dec)
                    except Exception:
                        max_pass_score = 0.0
                open_pass = 1 if max_pass_score >= 0.50 else 0

                shot_score = None
                shot_actor = -1
                if (
                    action.last_kick_robot_id >= 0
                    and papeis_do_time.get(action.last_kick_robot_id) == "ATACANTE"
                    and action.last_kick_speed >= 5.8
                ):
                    shot_actor = action.last_kick_robot_id
                    try:
                        shot_dec = get_best_shot_decision(world, shot_actor)
                        shot_score = extract_max_shot_score(shot_dec)
                    except Exception:
                        shot_score = 0.0

                tracker.update_events(
                    cycle_idx=cycle_idx,
                    timestamp_s=ts_rel,
                    carrier_id=carrier_id,
                    carrier_team=carrier_team,
                    min_inter_robot_dist_m=min_inter_dist,
                    area_invasion_flag=area_inv,
                    bb_last_pass_time=getattr(bb, 'last_pass_time', 0.0),
                    bb_last_passer_id=getattr(bb, 'last_passer_id', -1),
                    bb_pass_target_robot=getattr(bb, 'pass_target_robot', -1),
                    max_support_pass_score=max_pass_score,
                    shot_taken_score=shot_score,
                    shot_actor_id=shot_actor,
                    referee_state=ref_state,
                )

                ball_x = float(world.ball.x) if world.ball.visible else 0.0
                ball_y = float(world.ball.y) if world.ball.visible else 0.0
                telemetry.log_cycle({
                    "cycle_idx": cycle_idx,
                    "timestamp_s": round(ts_rel, 6),
                    "referee_cmd": bb.referee_command or "NONE",
                    "perception_ms": round(perception_ms, 4),
                    "maestro_ms": round(maestro_ms, 4),
                    "bt_utility_ms": round(bt_util_ms, 4),
                    "navigation_ms": round(nav_ms, 4),
                    "navigation_max_robot_ms": round(nav_max_ms, 4),
                    "comm_ms": round(comm_ms, 4),
                    "total_cycle_ms": round(total_cycle_ms, 4),
                    "active_robots": len(team_robots),
                    "ball_x": round(ball_x, 4),
                    "ball_y": round(ball_y, 4),
                    "carrier_id": carrier_id,
                    "carrier_team": carrier_team,
                    "role_switches": role_switches,
                    "min_support_opp_dist_m": round(min_support_opp_dist, 4),
                    "max_support_pass_score": round(max_pass_score, 4),
                    "open_pass_available": open_pass,
                    "min_inter_robot_dist_m": round(min_inter_dist, 4),
                    "area_invasion_flag": area_inv,
                })
                        
            # ==========================================
            # PAINEL DE DEBUG
            # ==========================================
            if not args.quiet and (time.perf_counter() - last_debug_time > 1.0):
                time_nome = "AMARELO" if bb.is_yellow else "AZUL"
                print(f"[{time_nome}] Estado do Juiz: {bb.referee_command}")
                for r_id, papel in bb.papeis.items():
                    print(f"  ID {r_id}: {papel}")
                print("-" * 30)
                last_debug_time = time.perf_counter()
                
            # ==========================================
            # CONTROLE DE FPS (60Hz)
            # ==========================================
            elapsed_time = time.perf_counter() - start_time
            sleep_time = cycle_time - elapsed_time
            if sleep_time > 0:
                time.sleep(sleep_time)
    finally:
        if telemetry is not None:
            telemetry.close()

if __name__ == "__main__":
    main()