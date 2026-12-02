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
    controller = NavigationManager(planner_type=cfg["planner"], max_vel=2.0, max_acc=3.0)
    action = ActionClient(port=porta_comando)
    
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
            
            # ==========================================
            # FASE 1: PERCEPÇÃO (Atualizar o WorldModel)
            # ==========================================
            cmd, stage, desig_x, desig_y = referee.get_latest_command()
            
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

            # ==========================================
            # FASE 2: O MAESTRO (Distribuição Tática)
            # ==========================================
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

            # ==========================================
            # FASE 3: COMPORTAMENTO E AÇÃO (Multi-Agente)
            # ==========================================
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
        pass

if __name__ == "__main__":
    main()