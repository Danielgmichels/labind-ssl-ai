import os
import socket
import struct
import sys

_PROTO_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "proto_msg")
if _PROTO_DIR not in sys.path:
    sys.path.append(_PROTO_DIR)

from state import ssl_gc_game_event_pb2, ssl_gc_referee_message_pb2


def parse_referee_packet(raw_bytes):
    """Parse a raw SSL GameController Referee protobuf packet into a state dict."""
    msg = ssl_gc_referee_message_pb2.Referee()
    msg.ParseFromString(raw_bytes)

    comando = ssl_gc_referee_message_pb2.Referee.Command.Name(msg.command)
    estagio = ssl_gc_referee_message_pb2.Referee.Stage.Name(msg.stage)

    designated_pos = None
    if msg.HasField("designated_position"):
        designated_pos = (
            msg.designated_position.x / 1000.0,
            msg.designated_position.y / 1000.0,
        )

    game_events = []
    for ev in msg.game_events:
        try:
            game_events.append(ssl_gc_game_event_pb2.GameEvent.Type.Name(ev.type))
        except ValueError:
            game_events.append(str(ev.type))

    return {
        "command": comando,
        "stage": estagio,
        "designated_pos": designated_pos,
        "yellow_score": int(msg.yellow.score),
        "blue_score": int(msg.blue.score),
        "yellow_fouls": int(msg.yellow.foul_counter),
        "blue_fouls": int(msg.blue.foul_counter),
        "yellow_cards": int(msg.yellow.yellow_cards),
        "blue_cards": int(msg.blue.yellow_cards),
        "game_events": game_events,
    }


# ==========================================
# MÓDULO 5: ÁRBITRO (Rede Multicast)
# ==========================================
class RefereeClient:
    def __init__(self, ip="224.5.23.1", port=10003):
        # Configuração de Socket Multicast (Assina o canal do Juiz)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('', port))
        
        mreq = struct.pack("4sl", socket.inet_aton(ip), socket.INADDR_ANY)
        self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        
        # Usa modo não-bloqueante para podermos esvaziar a fila como fizemos na Visão
        self.sock.setblocking(False)

    def _recv_latest_packet(self):
        latest_data = None
        try:
            while True:
                latest_data = self.sock.recv(65535)
        except BlockingIOError:
            pass
        return latest_data

    def get_latest_state(self):
        """Return the latest parsed Referee state dict, or None if no packet arrived."""
        latest_data = self._recv_latest_packet()
        if latest_data is None:
            return None
        try:
            return parse_referee_packet(latest_data)
        except Exception as e:
            print(f"Erro ao processar pacote do juiz: {e}")
            return None

    def get_latest_command(self):
        state = self.get_latest_state()
        if state is None:
            return None, None, None, None
        desig = state["designated_pos"]
        pos_x, pos_y = desig if desig is not None else (None, None)
        return state["command"], state["stage"], pos_x, pos_y